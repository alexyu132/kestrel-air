// SPDX-License-Identifier: MIT
/* Capture YUV420M and encode HEVC through DMA-BUF, without copying pixels.
 * Camera buffers stay out of the capture queue until the encoder returns them.
 */
#include "video/internal.h"
#include "video/video.h"
#include "video/slices.h"
#include "video/early_floor.h"
#include "camera/image.h"
#include "backends/ar9311/camera.h"
#include "app/state.h"
#include "app/settings.h"
#include "app/config.h"
#include "common/clock.h"
#include "radio/radio.h"
#include "unit/fc.h"
#include "kestrel_air.h"
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define BUFFERS 5   // also caps left_frames below the drop thread's 6 (video/video.c)
#define PLANES 3
#define CAPTURE V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
#define OUTPUT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
#define MMAP V4L2_MEMORY_MMAP
#define DMABUF V4L2_MEMORY_DMABUF

struct camera_plane { int fd; unsigned int size; };
struct coded_buffer { void *data; unsigned int size; };
static struct camera_plane camera[BUFFERS][PLANES];
static unsigned c_stride[PLANES];   // the camera planes' bytes a line
static int capture_fd = -1;
static int capture_running;

// The encoders: one for the whole picture, or one a strip (KA_CMD_STRIPS),
// each a channel of its own on the WAVE5 that reads its rows straight out of
// the camera's buffer (each plane's data_offset, which fpvOS's Wave5 patch
// honours). A strip is encoded as soon as its last row has landed, while the
// camera still writes the rows under it, so most of a picture is on the radio
// before its bottom is encoded: the WAVE5 hands a picture's bitstream out
// only at its end (0.9 ms + 6.3 us a row on the bench), slices or not. The
// ground joins the strips again and shows a picture once all of them are in.
#define STRIPS_MAX 4
// The most strips the mode now runs: 4 in every mode, 540p included
// (run 25; was 3 there). The 960x540 picture has 9 CTU rows, so 4
// strips share 3/2/2/2 CTU rows - coded 0-208, 176-336, 304-464 and
// 432-540 with the 16-row overlap, joins at 192/320/448. Geometry
// checked against the scaler 540p path: capture 960x540 (the CVISP
// dvp_scaler's 2:1 output from 1920x1080), enc_w 960, crop_x 0,
// strip offsets y * c_stride, every strip height even, last strip
// 108 rows coded as
// 112 with the conformance crop to 108 - the same alignment path
// 540p whole pictures already take (544 -> 540). The ground joiner
// is generic to 4 (StripLayout kMax 4, visible > overlap sums).
// Whether the Wave5 accepts a 108-row strip encode is bench-only:
// a create failure in 540p falls back to 1080p60 loudly
// (create_fail/venc_fallback_540), never a dead pipeline. The
// ground's strips setting still decides what is asked: at 3 the
// air runs 3, at 4 it now runs 4 in 540p too. 5 stays banned
// everywhere (STRIPS_MAX 4; 5 at 1080p was black video).
static int strips_max(void) { return STRIPS_MAX; }
struct strip {
    int fd, output_running, encoder_running;
    unsigned y, h;                       // its rows of the picture
    struct coded_buffer coded[BUFFERS];
};
static struct strip strip[STRIPS_MAX] = {{.fd = -1}, {.fd = -1}, {.fd = -1}, {.fd = -1}};
static int nstrips = 1;                  // encoders now: 1 (whole pictures), or 2-4 strips
// The columns coded, from a wider capture: the P1's 720p rows are 1920 wide
// (fpvOS sc231ai), of which its centre 1280 are the picture. crop_x: the
// luma bytes from a line's start (half that in chroma), a 64-byte multiple.
static unsigned enc_w, crop_x;
// Each strip codes strip_ov rows past each of its joins (KA_STRIP_OVERLAP: 16
// by default, 0-32 in eights), which the ground cuts off again (header byte
// KA_H_STRIP_OV): no join is at the edge a strip was coded to, where nothing
// is predicted from beyond and nothing deblocked across - the faint line two
// strips made there. Stock hides its seam the same way (2 x 16 rows).
static unsigned strip_ov;
static volatile int strips_wanted;       // asked for (KA_CMD_STRIPS), from the next channel
static void video_strips_lapse(void);    // a link where no ground asked for them: whole pictures
static unsigned held[BUFFERS];           // bit k: strip k's encoder has the camera buffer
static unsigned out_strip;               // the strip taken from its encoder next
static uint64_t out_pts;                 // ...of this picture
static int enabled, warmup;
static unsigned long submitted, received, returned;
// Stall diagnosis (540p bench): capture buffers delivered by the
// front end this channel, and when the last one came. The stall
// timer alone cannot tell sensor/VI no-delivery from encoder
// no-output; these counters can (stall_log below).
static unsigned long captured;
static uint64_t last_capture_us, channel_start_us;
static uint64_t progress;
static uint32_t capture_lag_us;   // row 0's capture -> the capture driver's stamp
static int slices;                // a whole picture's slices (KA_SLICE_COUNT)

// Per-strip encode time, submit -> coded out, aggregated and logged
// every 300 pictures: how long the WAVE5 itself takes a strip, apart
// from the readout stagger before the submit and the radio after it
// (the comparator's stated encode is 1.5 ms a picture; ours was
// unmeasured). Each submit's mono time is kept in a FIFO ring a
// strip, keyed by the capture stamp the coded buffer comes back
// with, so a dropped or evicted entry is skipped rather than
// mismatched with another picture's submit. Logging only - nothing
// reads these back, and no path waits on them.
#define ENC_TIMING_RING 16       // in flight a strip is at most BUFFERS; room to spare
#define ENC_TIMING_PICTURES 300
struct enc_timing { uint64_t stamp_us, submit_us; };
static struct enc_timing enc_ring[STRIPS_MAX][ENC_TIMING_RING];
static unsigned enc_ring_head[STRIPS_MAX], enc_ring_len[STRIPS_MAX];   // head: the oldest
static unsigned long enc_count[STRIPS_MAX];
static uint64_t enc_sum_us[STRIPS_MAX], enc_max_us[STRIPS_MAX];
// The fastest encode a strip: tear risk is set by the fastest
// encoder, not the mean (round9 section 4.2 - a simple scene encodes
// fast and catches the camera), so the floor calibration reads min.
static uint64_t enc_min_us[STRIPS_MAX];
static unsigned enc_pictures;    // whole pictures taken in this window

static void enc_timing_reset(void)
{
    memset(enc_ring_head, 0, sizeof(enc_ring_head));
    memset(enc_ring_len, 0, sizeof(enc_ring_len));
    memset(enc_count, 0, sizeof(enc_count));
    memset(enc_sum_us, 0, sizeof(enc_sum_us));
    memset(enc_max_us, 0, sizeof(enc_max_us));
    memset(enc_min_us, 0, sizeof(enc_min_us));
    enc_pictures = 0;
}
static int early_frac_eff_running, early_floor_running;   // the marks' fraction + its floor (below)
static const char *early_variant_running = "1080p";       // 540 variant class, for the log
static void enc_timing_submit(int k, uint64_t stamp_us, uint64_t submit_us)
{
    if (enc_ring_len[k] == ENC_TIMING_RING) {
        // Full: the oldest goes; its coded out finds no match and is skipped.
        enc_ring_head[k] = (enc_ring_head[k] + 1) % ENC_TIMING_RING;
        enc_ring_len[k]--;
    }
    enc_ring[k][(enc_ring_head[k] + enc_ring_len[k]) % ENC_TIMING_RING] =
        (struct enc_timing){ stamp_us, submit_us };
    enc_ring_len[k]++;
}
static void enc_timing_out(unsigned k, uint64_t stamp_us, uint64_t out_us, int picture_done)
{
    for (unsigned i = 0; i < enc_ring_len[k]; i++) {
        const struct enc_timing *e = &enc_ring[k][(enc_ring_head[k] + i) % ENC_TIMING_RING];
        if (e->stamp_us != stamp_us) continue;
        const uint64_t dt = out_us > e->submit_us ? out_us - e->submit_us : 0;
        enc_count[k]++;
        enc_sum_us[k] += dt;
        if (dt > enc_max_us[k]) enc_max_us[k] = dt;
        if (!enc_min_us[k] || dt < enc_min_us[k]) enc_min_us[k] = dt;
        // This one and anything older are done: coded comes out in
        // submit order a strip, so an older entry still here never will.
        enc_ring_head[k] = (enc_ring_head[k] + i + 1) % ENC_TIMING_RING;
        enc_ring_len[k] -= i + 1;
        break;
    }
    if (!picture_done || ++enc_pictures < ENC_TIMING_PICTURES) return;
    char mean_s[64], min_s[64], max_s[64]; int mn = 0, mi = 0, mx = 0;
    for (int s = 0; s < nstrips; s++) {
        mn += snprintf(mean_s + mn, sizeof(mean_s) - (size_t)mn, "%s%.2f", s ? "/" : "",
                       enc_count[s] ? enc_sum_us[s] / 1000.0 / (double)enc_count[s] : 0.0);
        mi += snprintf(min_s + mi, sizeof(min_s) - (size_t)mi, "%s%.2f", s ? "/" : "",
                       enc_min_us[s] / 1000.0);
        mx += snprintf(max_s + mx, sizeof(max_s) - (size_t)mx, "%s%.2f", s ? "/" : "",
                       enc_max_us[s] / 1000.0);
    }
    // The settings this window ran under ride the line (run 38): a
    // timing window without its Early Strip value, variant and strip
    // count cannot calibrate anything (round9 section 5).
    printf("video: strip encode submit->out ms mean %s min %s max %s (%u pictures, "
           "%dx%d %s strips %d early %d per mille floor %d)\n",
           mean_s, min_s, max_s, enc_pictures, width, height,
           early_variant_running, nstrips, early_frac_eff_running,
           early_floor_running);
    // The next window's aggregates; the rings keep their in-flight submits.
    memset(enc_count, 0, sizeof(enc_count));
    memset(enc_sum_us, 0, sizeof(enc_sum_us));
    memset(enc_max_us, 0, sizeof(enc_max_us));
    memset(enc_min_us, 0, sizeof(enc_min_us));
    enc_pictures = 0;
}

// Encoding before the picture is all in memory (the capture driver at depth 1,
// which hands a buffer over as its frame starts to land): a mark in the luma
// row KA_EARLY_ROW (768) is overwritten when the camera has written that far,
// and only then does the buffer go to the encoder. The encoder reads rows about
// twice as fast as the camera writes them (8 ms against 15.6 for the picture),
// so from there it reaches the bottom after the last row lands: 5.5 ms sooner
// than depth 2. With an exposure toggled every 100 ms, 600 pictures came out
// whole from rows 704 and 768, half of them torn from 576 (the encoder caught
// up with the camera). A buffer goes back to the camera only once its last
// row has landed too, by the clock (the rows land at the line rate, the last
// 15.6 ms after the stamp): queued while still being written - as warm-up and
// a disabled input do - its late rows land on the mark set for its next
// frame, and from then on every mark is already overwritten at hand-over.
// The stock app does the same with marks, in two strips. 0: off (depth 2 and
// up, where a buffer comes whole, a frame later).
static const uint8_t early_mark[8] = {0x01, 0xfe, 0x02, 0xfd, 0x03, 0xfc, 0x04, 0xfb};
static uint8_t *camera_y[BUFFERS];
static unsigned requeue;          // buffers done with, their last row still to land
static uint64_t landed_at[BUFFERS];   // when each buffer's last row has landed (mono us)
static uint32_t land_us;          // the stamp -> its frame's last row landed
// Per-strip early submit (encode during readout, inside a strip): the
// fraction of a strip's coded rows that must have landed before its
// encoder is given the strip (KA_EARLY_STRIP_FRAC, per mille, default
// 650, clamped 400..950, with a mode-dependent floor at 540p -
// video/early_floor.h). The race: the camera writes Lc us a row, the
// encoder reads Le us a row; the encoder must not pass the camera before
// the strip's last row lands, which needs a gap at submit of at least
// H*(1-Le/Lc) rows - 0.575*H at Lc=14.8, Le=6.3 us. 0.65 leaves the
// encoder ~0.18*H rows behind the camera when the strip ends. Below
// 0.575 the encoder catches the camera mid-strip and reads rows that
// have not landed yet (stale rows from the buffer's previous frame,
// which decodes as a plausible-looking torn picture - there is no
// in-band error for it, so the fraction must be bench-calibrated, see
// docs/ar9311.md "Encode during readout"). Alex's unit runs 55% with
// no seams (2026-12-10), so either the encoder is slower than the
// 6.3 us/row model (clean at fraction f implies Le >= Lc*(1-f):
// 55% -> Le >= 6.7 us/row; measured strip span 10.3-11.3 ms also
// suggests a slower encoder than modelled) or stale rows were not
// visible in his test scene. Range extended to 40% at his request,
// default unchanged 65%; below 55% is calibration territory - seams
// on a moving high-contrast scene are the test. The create log prints
// the implied Le bound so a clean/seamed result calibrates the model.
// 0 disables: marks at each
// strip's last row, as before.
// The fraction the ground set live (VIDEO > Early Strip,
// KA_CMD_EARLY_STRIP_FRAC): -1 while no command has come, when the env
// default above applies. What the running channel was created with, for
// the setter's change test below.
static int early_frac_set = -1, early_frac_running = -1;
static int early_strip_frac(void) {
	return early_frac_clamp(early_frac_set >= 0 ? early_frac_set
	                                            : env_int("KA_EARLY_STRIP_FRAC", 650));
}
static unsigned early_forced[STRIPS_MAX];  // strips submitted by force, not by mark
static unsigned early_n, early_past;  // pictures released at their row, and already past it
static uint64_t early_wait_us[STRIPS_MAX];
static size_t camera_y_size[BUFFERS];
static unsigned y_stride;
// The marked rows: a whole picture's KA_EARLY_ROW, or each strip's last row.
// None (nmarks 0) where a buffer comes whole (depth 2 and up).
static int early_row, nmarks, mark_row[STRIPS_MAX];
static int waiting = -1, waiting_next;   // the buffer whose rows are landing, its strip next
static struct timeval waiting_stamp;
static volatile uint8_t *early_at(unsigned index, int k) { return camera_y[index] + (size_t)mark_row[k] * y_stride; }
static int early_landed(unsigned index, int k) {
    volatile uint8_t *p = early_at(index, k);
    for (int i = 0; i < 8; i++) if (p[i] != early_mark[i]) return 1;
    return 0;
}

// The 540p scaler discriminator, marked-buffer extent: is the main luma
// plane really written 960x540, or does the scaler port feed only a
// preview/stats path while the plane still lands 1920x1080 (the cheap
// fail the stock disassembly named)? Sentinels go into each capture
// buffer before it is queued - right of column 960 on sampled rows,
// below row 540 (the allocation holds 1088 rows at the 2048 stride, so
// both are inside it and outside the coded picture) - and are read back
// when the buffer comes round again, its frame long landed (give_back
// holds it until landed_at at depth 1; at depth 2 it arrives whole).
// Confined to 960x540: every sentinel survives. Still writing the full
// frame: the right and below samples are overwritten. Logged for the
// first checks, on the first exceed, and every 300; counters ride the
// same line. Luma only - the chroma planes are not mapped here.
static const uint8_t extent_mark[8] = {0xa5, 0x5a, 0xa5, 0x5a, 0xc3, 0x3c, 0xc3, 0x3c};
static int extent_on;                    // this channel is the scaler 540p
static unsigned extent_armed[BUFFERS];   // sentinels written, not yet read back
static unsigned long extent_checks, extent_right, extent_below;
static const unsigned extent_right_rows[] = {0, 135, 270, 405, 539};
static const unsigned extent_below_rows[] = {540, 544, 600, 1079};

static int extent_survives(unsigned index, unsigned row, unsigned col) {
    size_t off = (size_t)row * y_stride + col;
    if (off + 8 > camera_y_size[index]) return -1;
    volatile uint8_t *p = camera_y[index] + off;
    for (int i = 0; i < 8; i++) if (p[i] != extent_mark[i]) return 0;
    return 1;
}
static void extent_check(unsigned index) {
    unsigned right = 0, below = 0, nright = 0, nbelow = 0;
    for (unsigned i = 0; i < sizeof(extent_right_rows) / sizeof(*extent_right_rows); i++) {
        int r = extent_survives(index, extent_right_rows[i], 960);
        if (r >= 0) { nright++; right += !r; }
    }
    for (unsigned i = 0; i < sizeof(extent_below_rows) / sizeof(*extent_below_rows); i++)
        for (unsigned col = 0; col <= 960; col += 960) {
            int r = extent_survives(index, extent_below_rows[i], col);
            if (r >= 0) { nbelow++; below += !r; }
        }
    extent_checks++;
    extent_right += right > 0;
    extent_below += below > 0;
    if (extent_checks <= 5 || extent_checks % 300 == 0 ||
        ((right || below) && extent_right + extent_below == 1))
        printf("video: 540p extent check %lu: right of 960 cols %u/%u overwritten, "
               "below 540 rows %u/%u (checks with exceed: right %lu below %lu) - %s\n",
               extent_checks, right, nright, below, nbelow,
               extent_right, extent_below,
               right || below ? "main plane writes past 960x540: scaler port is not the main output"
                              : "main plane confined to 960x540");
}
static void extent_arm(unsigned index) {
    for (unsigned i = 0; i < sizeof(extent_right_rows) / sizeof(*extent_right_rows); i++) {
        size_t off = (size_t)extent_right_rows[i] * y_stride + 960;
        if (off + 8 <= camera_y_size[index])
            for (int j = 0; j < 8; j++) camera_y[index][off + j] = extent_mark[j];
    }
    for (unsigned i = 0; i < sizeof(extent_below_rows) / sizeof(*extent_below_rows); i++)
        for (unsigned col = 0; col <= 960; col += 960) {
            size_t off = (size_t)extent_below_rows[i] * y_stride + col;
            if (off + 8 <= camera_y_size[index])
                for (int j = 0; j < 8; j++) camera_y[index][off + j] = extent_mark[j];
        }
    extent_armed[index] = 1;
}

// A coded picture handed out a slice at a time - each VCL NAL unit, the
// parameter sets with the first. The encoder gives the whole picture at once,
// but sent in slices the top of it can be decoded and lit on the goggle while
// the rest is still in the air. It is copied out of the encoder's buffer
// first, in one go: that buffer is uncached, and looking for the slices in it
// a byte at a time took 6 ms a picture.
static struct {
    int on, key;
    unsigned strip;     // the strip it is (strips)
    uint8_t *data;
    size_t size, len, at;
    uint64_t pts;
} pic;
int tune[T_N];

static int xioctl(int fd, unsigned long request, void *arg)
{
	int ret;
	do { ret = ioctl(fd, request, arg); } while (ret < 0 && errno == EINTR);
	return ret;
}

static void cleanup(void)
{
	image_pause();
	enum v4l2_buf_type type = CAPTURE;
	if (capture_running) xioctl(capture_fd, VIDIOC_STREAMOFF, &type);
	for (int k = 0; k < STRIPS_MAX; k++) {
		struct strip *s = &strip[k];
		type = OUTPUT;
		if (s->output_running) xioctl(s->fd, VIDIOC_STREAMOFF, &type);
		type = CAPTURE;
		if (s->encoder_running) xioctl(s->fd, VIDIOC_STREAMOFF, &type);
		for (unsigned int i = 0; i < BUFFERS; i++)
			if (s->coded[i].data && s->coded[i].data != MAP_FAILED)
				munmap(s->coded[i].data, s->coded[i].size);
		if (s->fd >= 0) close(s->fd);
		memset(s, 0, sizeof(*s));
		s->fd = -1;
	}
	for (unsigned int i = 0; i < BUFFERS; i++) {
		if (camera_y[i]) { munmap(camera_y[i], camera_y_size[i]); camera_y[i] = NULL; }
		for (unsigned int j = 0; j < PLANES; j++)
			if (camera[i][j].fd >= 0) { close(camera[i][j].fd); camera[i][j].fd = -1; }
	}
	if (capture_fd >= 0) close(capture_fd);
	capture_fd = -1;
    capture_running = 0;
    memset(held, 0, sizeof(held));
    pic.on = 0;
    out_strip = 0;
    waiting = -1;
    requeue = 0;
    venc_running = shared.venc_running = 0;
    left_frames = 0;
}

// A channel that cannot be made or started is fatal - except in the
// scaler 960x540@60, whose front end is unproven: there
// the partial channel is torn down
// and -1 returned, and the read loop falls back to 1080p60 once
// (video/video.c, app_fallback_1080) instead of the process ending in a
// mode the ground can ask for again. Every other mode exits as before.
// Called with venc_mtx held, as the create/start that use the fds are.
static int create_fail(const char *what)
{
	perror(what);
	if (height != 540) exit(EXIT_FAILURE);
	fprintf(stderr, "video: 960x540 channel failed (%s)\n", what);
	cleanup();
	return -1;
}

// A capture or encoder fault while streaming tears the channel down here and
// the read loop makes a new one (video/video.c), so a passing fault costs a
// moment of video, not the process (the supervisor gives up after 5 short
// runs). More than RECOVER_MAX in a minute is no passing fault: exit. Called
// with venc_mtx held, as every user of the fds holds it.
//
// In the scaler 540p a fault before this channel has delivered a picture
// (no frames from the front end: the stall in get_frame, buffers in error,
// the controls never starting), or a second fault inside the minute, is
// the mode not working rather than a passing fault: the read loop is told
// to fall back to 1080p60 (venc_fallback_540) instead of remaking the 540p
// channel until the count above ends the process in it. One fault after
// pictures have flowed still just remakes the channel, as at 1080p.
#define RECOVER_MAX 5
static int recover(const char *what)
{
	static uint64_t since;
	static int count;
	perror(what);
	uint64_t now = mono_us();
	if (!since || now - since > 60000000) { since = now; count = 0; }
	if (++count > RECOVER_MAX && height != 540) {
		fprintf(stderr, "video: %d camera/encoder faults in a minute at %dx%d - "
				"exiting for the supervisor\n", count, width, height);
		exit(EXIT_FAILURE);
	}
	if (height == 540 && (!received || count > 1)) {
		fprintf(stderr, "video: 960x540 fault (%s, %s, fault %d this minute) - "
				"falling back to 1920x1080@60\n", what,
			received ? "after pictures" : "no picture yet", count);
		venc_fallback_540 = 1;
	}
	// Run 54: name the verdict the same way every time - remake,
	// fall back, or exit - with the mode and whether pictures had
	// flowed, so a stall log reads as one of the three recoveries
	// without reconstructing it from the fault count.
	printf("video: %s at %dx%d (%s) - a new encoder channel (fault %d this minute, "
	       "exit past %d)\n", what, width, height,
	       received ? "after pictures" : "no picture yet", count, RECOVER_MAX);
	cleanup();
	return -1;
}

static int checked(int fd, unsigned long request, void *arg, const char *what)
{
	return xioctl(fd, request, arg) ? create_fail(what) : 0;
}

static struct v4l2_buffer buffer(unsigned int type, unsigned int memory,
		unsigned int index, unsigned int planes, struct v4l2_plane *p)
{
	return (struct v4l2_buffer) {
		.type = type, .memory = memory, .index = index,
		.length = planes, .m.planes = p,
	};
}

static int queue_camera(unsigned int index)
{
	if (extent_on && camera_y[index]) {
		if (extent_armed[index]) extent_check(index);
		extent_arm(index);
	}
	if (nmarks) {
		for (int k = 0; k < nmarks; k++) {
			volatile uint8_t *m = early_at(index, k);
			for (int i = 0; i < 8; i++) m[i] = early_mark[i];
		}
		__sync_synchronize();
	}
	struct v4l2_plane p[PLANES] = {0};
	struct v4l2_buffer b = buffer(CAPTURE, MMAP, index, PLANES, p);
	return xioctl(capture_fd, VIDIOC_QBUF, &b);
}

// Done with a camera buffer: back to the camera now, or once its frame has
// all landed (early mode).
static int give_back(unsigned index)
{
	if (nmarks && mono_us() < landed_at[index]) {
		requeue |= 1u << index;
		return 0;
	}
	return queue_camera(index);
}

static int request_buffers(int fd, unsigned int type, unsigned int memory)
{
	struct v4l2_requestbuffers r = {
		.type = type, .memory = memory, .count = BUFFERS,
	};
	if (checked(fd, VIDIOC_REQBUFS, &r, "REQBUFS")) return -1;
	if (r.count < BUFFERS) { errno = ENOMEM; return create_fail("buffer count"); }
	return 0;
}

static int set_control(int fd, unsigned int id, int value)
{
	struct v4l2_control c = { .id = id, .value = value };
	return xioctl(fd, VIDIOC_S_CTRL, &c);
}

static int control(int fd, unsigned int id, int value)
{
	return set_control(fd, id, value) ? create_fail("encoder control") : 0;
}

// Intra refresh (KA_IR above 0, the default): each picture codes a band of
// CTU rows intra, so keyframes come only when the ground asks for one
// (video_enable_idr) and no picture is much larger than the others. The WAVE5
// moves its band one CTU row a picture whatever the band's width: a sweep is
// the picture's CTU rows, 17 at 1080p (0.28 s), and KA_IR, KA_IR_MODE and
// KA_IR_QP pick nothing here. Constrained intra prediction keeps refreshed
// rows from predicting off rows that are not yet: a ground joining mid-stream
// sees an exact picture after one sweep (17-19 pictures on the bench), not
// after 67. A kernel without fpvOS's Wave5 intra refresh patch refuses the
// control; the stream then keeps periodic keyframes and says so.
//
// Strips refresh by CTU columns (fpvOS's Wave5 patch 0017): by rows each
// strip's band is 2 CTU rows whatever its height, 4 strips coding half of
// every picture intra; by columns the band is 2 columns of each strip, 2 of
// the whole picture together (6.7% at 1920 wide, against 11.8% for whole
// pictures by rows) whatever the number of strips. A sweep is the picture's
// 30 columns (0.5 s); a lost picture is cleaned up after one, as by rows. A
// kernel without the patch: strips by rows, as before.
#define V4L2_CID_WAVE5_INTRA_REFRESH_COLUMNS (V4L2_CID_CODEC_BASE | 0x1f00)
// fpvOS Wave5 0041: the outer quarters' QP over the centre's (Focus Mode).
#define V4L2_CID_WAVE5_SIDE_QP (V4L2_CID_CODEC_BASE | 0x1f01)
int ar9311_side_qp;          // the encoder has it (known once one is made)
static int side_qp_now = -1; // what the encoders have now, -1 not set
static int ir_on, ir_kernel = 1, ir_columns = 1;
static int ir_period_used;   // run 48: sweep pictures, for the create log
static int ir_wanted(void) { return env_int("KA_IR", 2) > 0; }


// A strip's share of the bitrate: its share of the rows coded (the overlaps
// counted in each strip that codes them).
static int strip_kbps(int kbps, int k) {
	if (nstrips < 2) return kbps;
	unsigned coded = 0;
	for (int i = 0; i < nstrips; i++) coded += strip[i].h;
	int v = (int)((int64_t)kbps * strip[k].h / (coded ? coded : 1));
	return v < 64 ? 64 : v;
}

// One encoder: the whole picture (k 0 alone) or strip k, `kbps` its share.
// -1 where it could not be made in the scaler 540p (create_fail has torn
// the partial channel down); any other mode exits there.
static int encoder_create(int k, const char *path, const struct v4l2_format *cf, int kbps) {
	struct strip *s = &strip[k];
	const struct v4l2_pix_format_mplane *f = &cf->fmt.pix_mp;
	s->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (s->fd < 0) return create_fail("open encoder");
	struct v4l2_format ef = *cf;
	ef.type = OUTPUT;
	ef.fmt.pix_mp.width = enc_w;
	ef.fmt.pix_mp.height = s->h;
	for (unsigned int j = 0; j < PLANES; j++)
		ef.fmt.pix_mp.plane_fmt[j].sizeimage = nstrips == 1 && !crop_x ? camera[0][j].size :
			(j ? (s->h + 1) / 2 : s->h) * c_stride[j];
	if (checked(s->fd, VIDIOC_S_FMT, &ef, "encoder source S_FMT")) return -1;
	for (unsigned int j = 0; j < PLANES; j++) {
		// What it reads from its rows on must be in the camera's buffer.
		const unsigned off = (j ? s->y / 2 : s->y) * c_stride[j] + (j ? crop_x / 2 : crop_x);
		if (ef.fmt.pix_mp.plane_fmt[j].bytesperline != f->plane_fmt[j].bytesperline ||
		    off + ef.fmt.pix_mp.plane_fmt[j].sizeimage > camera[0][j].size) {
			fprintf(stderr, "video: encoder plane %u stride %u vs camera %u, needs %u+%u of %u\n",
				j, ef.fmt.pix_mp.plane_fmt[j].bytesperline,
				f->plane_fmt[j].bytesperline, off,
				ef.fmt.pix_mp.plane_fmt[j].sizeimage, camera[0][j].size);
			errno = EINVAL; return create_fail("unsupported camera/encoder format (stride/size)");
		}
	}
	ef = (struct v4l2_format) { .type = CAPTURE };
	ef.fmt.pix_mp = (struct v4l2_pix_format_mplane) {
		.width = enc_w, .height = s->h, .pixelformat = V4L2_PIX_FMT_HEVC,
		.field = V4L2_FIELD_NONE, .num_planes = 1,
	};
	if (checked(s->fd, VIDIOC_S_FMT, &ef, "encoder HEVC S_FMT")) return -1;
	// Wave5 coded frmsize step is 8: 960x540 comes back 960x544 (last
	// strip 172 -> 176). Accept the aligned size and set the
	// conformance window to the exact picture below; rejecting it
	// made 540p60 deterministically unmakeable.
	if (ef.fmt.pix_mp.width != (enc_w + 7) / 8 * 8 ||
	    ef.fmt.pix_mp.height != (s->h + 7) / 8 * 8 ||
	    ef.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_HEVC || ef.fmt.pix_mp.num_planes != 1) {
		fprintf(stderr, "video: encoder coded format %ux%u fourcc %08x planes %u, wanted %ux%u HEVC 1\n",
			ef.fmt.pix_mp.width, ef.fmt.pix_mp.height,
			ef.fmt.pix_mp.pixelformat, ef.fmt.pix_mp.num_planes, enc_w, s->h);
		errno = EINVAL; return create_fail("unsupported camera/encoder format (coded)");
	}
	if (ef.fmt.pix_mp.width != enc_w || ef.fmt.pix_mp.height != s->h) {
		struct v4l2_selection sel = { .type = OUTPUT, .target = V4L2_SEL_TGT_CROP,
			.r = { 0, 0, (int)enc_w, (int)s->h } };
		if (checked(s->fd, VIDIOC_S_SELECTION, &sel, "encoder crop"))
			return create_fail("unsupported camera/encoder format (crop)");
		if (sel.r.width != (int)enc_w || sel.r.height != (int)s->h) {
			fprintf(stderr, "video: encoder crop %dx%d, wanted %ux%u\n",
				sel.r.width, sel.r.height, enc_w, s->h);
			errno = EINVAL;
			return create_fail("unsupported camera/encoder format (crop)");
		}
		printf("video: encoder coded %ux%u, conformance crop to %ux%u\n",
		       ef.fmt.pix_mp.width, ef.fmt.pix_mp.height, enc_w, s->h);
	}
	struct v4l2_streamparm sp = { .type = OUTPUT };
	sp.parm.output.timeperframe = (struct v4l2_fract) {1, (unsigned)src_fps};
	if (checked(s->fd, VIDIOC_S_PARM, &sp, "encoder frame rate")) return -1;
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL, V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1)) return -1;
	if (!k) {
		struct v4l2_queryctrl q = { .id = V4L2_CID_WAVE5_SIDE_QP };
		ar9311_side_qp = ioctl(s->fd, VIDIOC_QUERYCTRL, &q) == 0;
	}
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_BITRATE, kbps * 1000)) return -1;
	if (!k) ir_on = ir_wanted() && ir_kernel;
	// The band sweeps the encoder's own CTU rows (a strip's in fewer
	// pictures), or a strip's CTU columns.
	int ir_period = (int)(s->h + 63) / 64;
	if (ir_on && nstrips > 1 && ir_columns) {
		if (set_control(s->fd, V4L2_CID_WAVE5_INTRA_REFRESH_COLUMNS, 1) == 0) {
			ir_period = (int)(enc_w + 63) / 64;
		} else {
			if (k) return create_fail("intra refresh by columns on a strip");
			perror("intra refresh by columns (a kernel without fpvOS's Wave5 patch 0017), strips by rows");
			ir_columns = 0;
		}
	}
	if (ir_on && set_control(s->fd, V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD, ir_period)) {
		if (k) return create_fail("intra refresh on a strip");
		perror("intra refresh (a kernel without fpvOS's Wave5 patch), periodic keyframes");
		ir_kernel = ir_on = 0;
	}
	if (!k) ir_period_used = ir_on ? ir_period : 0;
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, ir_on ? 0 : src_fps)) return -1;
	if (ir_on && control(s->fd, V4L2_CID_MPEG_VIDEO_HEVC_CONST_INTRA_PRED, 1)) return -1;
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1)) return -1;
	// Rate control by blocks over a 50 ms buffer: every picture near its share.
	// With picture-level control over the driver's 1 s buffer, one picture in
	// a few came out at 33-45 KiB whatever the bitrate, each over the 1.2 x
	// average that cuts it by a fifth (video/video.c): 34 cuts in 45 s, the
	// bitrate down to 3.8 Mbit/s of 12. Either alone: the buffer 37-40 cuts,
	// blocks 15 (8.7 Mbit/s); both: none, 12 Mbit/s, largest 1.2 x average.
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_VBV_SIZE, env_int("KA_VBV_MS", 50))) return -1;
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE, env_int("KA_CU_RC", 1) != 0)) return -1;
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP, 35)) return -1;
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 1)) return -1;
	// Whole pictures: slices of whole CTU rows (64 px), 4 at 1080p60 - 5, 5,
	// 5 and 2 rows. A strip is one slice.
	if (nstrips == 1) {
		slices = env_int("KA_SLICE_COUNT", slice_count_default(f->height, 60));
		const int rows = (int)(f->height + 63) / 64, per = (rows + (slices > 1 ? slices : 1) - 1) / (slices > 1 ? slices : 1);
		if (slices > 1) {
			if (control(s->fd, V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE, V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB)) return -1;
			if (control(s->fd, V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB, per * (int)((enc_w + 63) / 64))) return -1;
		}
	}
	if (control(s->fd, V4L2_CID_MPEG_VIDEO_AU_DELIMITER, 0)) return -1;
	if (request_buffers(s->fd, OUTPUT, DMABUF)) return -1;
	if (request_buffers(s->fd, CAPTURE, MMAP)) return -1;
	for (unsigned int i = 0; i < BUFFERS; i++) {
		struct v4l2_plane p = {0};
		struct v4l2_buffer b = buffer(CAPTURE, MMAP, i, 1, &p);
		if (checked(s->fd, VIDIOC_QUERYBUF, &b, "coded QUERYBUF")) return -1;
		s->coded[i].size = p.length;
		s->coded[i].data = mmap(NULL, p.length, PROT_READ, MAP_SHARED,
				s->fd, p.m.mem_offset);
		if (s->coded[i].data == MAP_FAILED) return create_fail("coded mmap");
		if (checked(s->fd, VIDIOC_QBUF, &b, "coded QBUF")) return -1;
	}
	return 0;
}

int venc_create(int kbps) {
    static int initialized;
    char camera_path[128], encoder_path[128];
    if (!initialized) {
        for (unsigned i=0;i<BUFFERS;i++) for(unsigned j=0;j<PLANES;j++) camera[i][j].fd=-1;
        atexit(cleanup);
        initialized=1;
    }
    if (ar9311_node("ar-cvisp",camera_path,sizeof(camera_path)) ||
        ar9311_node("C&M Wave5 VPU encoder",encoder_path,sizeof(encoder_path))) return -1;
    side_qp_now=-1;   // the new encoders' side QP is 0: roi_update sets it again
    capture_fd=open(camera_path,O_RDWR|O_NONBLOCK|O_CLOEXEC);
    if(capture_fd<0) return create_fail("open camera");
    kbps=kbps<128?128:kbps>40000?40000:kbps;   // the encoder's own range, as the Lite's; radio_tgt_bitrate keeps to the link and the goggle's cap
	struct v4l2_format cf = { .type = CAPTURE };
	if (checked(capture_fd, VIDIOC_G_FMT, &cf, "camera G_FMT")) return -1;
	struct v4l2_pix_format_mplane *f = &cf.fmt.pix_mp;
	if (f->pixelformat != V4L2_PIX_FMT_YUV420M || f->num_planes != PLANES) {
		fprintf(stderr, "video: camera format %ux%u fourcc %08x planes %u, wanted YUV420M %d planes\n",
			f->width, f->height, f->pixelformat, f->num_planes, PLANES);
		errno = EINVAL; return create_fail("unsupported camera/encoder format (camera)");
	}
	for (unsigned int j = 0; j < PLANES; j++) c_stride[j] = f->plane_fmt[j].bytesperline;
	// The picture's columns: all of the capture's, or its centre
	// `width` (the 720p rows). The scaler 540p capture is exactly
	// the announced 960x540 - the CVISP dvp_scaler's 2:1 output
	// from the sensor's 1920x1080 - coded full width, crop_x 0,
	// full field of view. The bench binned variant captures
	// 960x544 and the picture is its top 540 rows (encoder crop
	// 544 -> 540; strips are computed on the picture height, so
	// the bottom 4 rows are never read). A 540p capture neither
	// 960x540 nor 960x544 is a mismatch, and the fallback's to
	// answer.
	const int binned544_cap = height == 540 && f->width == 960 && f->height == 544;
	// TEMPORARY debug540 width-lie: capture declared 1920x544 (the
	// sensor binned 960x544), picture its centre 960 columns, top
	// 540 rows. Remove with the debug menu.
	const int widthlie_cap = height == 540 && f->width == 1920 && f->height == 544;
	if ((f->height != (unsigned)height && !binned544_cap && !widthlie_cap) ||
	    f->width < (unsigned)width ||
	    (height == 540 && f->width != 960 && !widthlie_cap) ||
	    (unsigned)width % 16) {
		fprintf(stderr, "video: capture is %ux%u, the picture %dx%d\n",
			f->width, f->height, width, height);
		errno = EINVAL; return create_fail("capture dimensions");
	}
	printf("video: capture format %ux%u strides %u/%u/%u planes %u (picture %dx%d)\n",
	       f->width, f->height, c_stride[0], c_stride[1], c_stride[2],
	       f->num_planes, width, height);
	enc_w = (unsigned)width;
	crop_x = (f->width - enc_w) / 2 & ~63u;
	extent_on = height == 540 && f->width == 960;
	extent_checks = extent_right = extent_below = 0;
	memset(extent_armed, 0, sizeof(extent_armed));
	if (extent_on)
		printf("video: 540p scaler capture %ux%u strides %u/%u/%u, coding full width (crop_x %u), extent check armed\n",
		       f->width, f->height, c_stride[0], c_stride[1],
		       c_stride[2], crop_x);
	if (binned544_cap)
		printf("video: 540p binned capture %ux%u strides %u/%u/%u, coding top 540 rows (crop 544->540, crop_x %u)\n",
		       f->width, f->height, c_stride[0], c_stride[1],
		       c_stride[2], crop_x);
	if (widthlie_cap)
		printf("video: 540p width-lie capture %ux%u strides %u/%u/%u, coding centre 960x540 (crop_x %u)\n",
		       f->width, f->height, c_stride[0], c_stride[1],
		       c_stride[2], crop_x);
	// The strips: the picture's CTU rows (64) shared out, the top ones a row
	// more where they do not divide - 5, 4, 4 and 4 rows at 1080p (the last
	// 248 lines), 6, 6 and 5, or 9 and 8; 3, 3 and 3 at 540p's 3, 3, 2, 2
	// and 2 at its 4 - each joined to the next on a CTU row and coded
	// strip_ov rows past each of its joins: 0-336, 304-592, 560-848 and
	// 816-1080 at 4, 0-208, 176-400 and 368-540 at 540p's 3,
	// 0-208, 176-336, 304-464 and 432-540 at 540p's 4.
	{
		// Strips cover the picture, not the capture: identical
		// except the binned 544 capture, whose bottom 4 rows the
		// 540 picture crops away.
		const unsigned rows = ((unsigned)height + 63) / 64;
		nstrips = strips_wanted > 1 ? strips_wanted : 1;
		if (nstrips > strips_max()) nstrips = strips_max();
		if ((unsigned)nstrips > rows) nstrips = (int)rows;
		const int ov = env_int("KA_STRIP_OVERLAP", 16);
		strip_ov = nstrips > 1 && ov > 0 && ov <= 32 && ov % 8 == 0 ? (unsigned)ov : 0;
		unsigned y = 0;
		for (int k = 0; k < nstrips; k++) {
			const unsigned r = rows / (unsigned)nstrips + ((unsigned)k < rows % (unsigned)nstrips);
			const unsigned end = k == nstrips - 1 ? (unsigned)height : y + r * 64;
			strip[k].y = k ? y - strip_ov : 0;
			strip[k].h = (k == nstrips - 1 ? end : end + strip_ov) - strip[k].y;
			y += r * 64;
		}
	}
	{
		unsigned depth = 0;
		FILE *d = fopen("/sys/module/ar_cvisp/parameters/depth", "r");
		if (d) { if (fscanf(d, "%u", &depth) != 1) depth = 0; fclose(d); }
		// Row 768 of 1080, as far down the picture at another height (512 of 720, 384 of 540).
		early_row = depth == 1 ? env_int("KA_EARLY_ROW", height * 64 / 90) : 0;
		if (early_row < 0 || early_row >= height) early_row = 0;
		uint32_t line = 0, rows = 0, exp = 0;
		if (early_row && ar9311_sensor_timing(&line, &rows, &exp)) early_row = 0;
		land_us = (uint32_t)((uint64_t)line * rows / 1000000) + 200;   // 16.2 ms at 1080p60 and scaler 540p60 (sensor rows 1080 either way)
		memset(landed_at, 0, sizeof(landed_at));
		y_stride = f->plane_fmt[0].bytesperline;
		// The marks: a whole picture goes at KA_EARLY_ROW, a strip once
		// enough of its rows are in for its encoder - which reads ~2.35x
		// the camera - not to catch the camera before the strip ends
		// (early_strip_frac, above). The mark is on the gap: the rows
		// from the strip's first coded row to the mark.
		// The mode-dependent Early Strip floor (run 38,
		// video/early_floor.h): at 540p the coded rows land at a
		// different rate per variant, so a fraction that is clean
		// at 1080p tears strips there by design and confounds the
		// variant bench. The requested value is kept; the marks
		// run the effective one, and both are logged.
		uint32_t srows = rows;
		if (!srows) {
			uint32_t l2 = 0, e2 = 0;
			if (ar9311_sensor_timing(&l2, &srows, &e2)) srows = 0;
		}
		const int floor = early_floor_permille(height, (int)f->width,
		                                       (int)f->height, srows);
		const int frac_req = early_strip_frac();
		const int frac = early_frac_effective(frac_req, floor);
		early_variant_running =
			height != 540 ? (height == 720 ? "720p" : "1080p") :
			f->height == 544 ? (f->width == 960 ? "540-binned544" : "540-widthlie") :
			f->width == 960 && f->height == 540 ?
				(srows == 540 ? "540-rowbin" : "540-scaler") : "540-unknown";
		if (nstrips == 1 && early_row) {
			// Whole pictures take the same floor (run 41): the
			// default mark at 64/90 of the height is under both
			// 540p floors, so an unguarded whole-picture bench
			// tears by design. Log-only at 1080p/720p (floor 0).
			const int guarded = early_whole_row(height, early_row, floor);
			if (guarded != early_row)
				printf("video: WARNING whole-picture early row %d is under the %s floor %d per mille - "
				       "mark runs row %d of %d\n",
				       early_row, early_variant_running, floor, guarded, height);
			early_row = guarded;
		}
		if (frac != frac_req)
			printf("video: WARNING early strip %d per mille is under the %s floor %d - "
			       "marks run %d per mille (a lower value tears strips in this mode; "
			       "OFF or >= %d to silence)\n",
			       frac_req, early_variant_running, floor, frac, floor);
		nmarks = !early_row ? 0 : nstrips == 1 ? 1 : nstrips;
		for (int k = 0; k < nmarks; k++) {
			if (nstrips == 1) {
				mark_row[k] = early_row;
			} else {
				mark_row[k] = frac <= 0
					? (int)(strip[k].y + strip[k].h - 1)
					: (int)strip[k].y + (int)strip[k].h * frac / 1000;
			}
		}
		if (nstrips > 1 && early_row && frac) {
			// us per coded row landing: the scaler's coded row
			// takes two sensor rows, every other mode one.
			const double lc = (line / 1000000.0) *
				(floor == 900 && f->width == 960 && f->height == 540 ? 2.0 : 1.0);
			printf("video: strips go to their encoders at %d.%d%% of each strip's rows "
			       "(camera %.2f us/coded row; clean here implies encoder >= %.2f us/row, model 6.3)\n",
			       frac / 10, frac % 10, lc, lc * (1000 - frac) / 1000.0);
		}
		/* What this channel runs: a live change compares against
		 * the requested value, so re-sending it never recreates. */
		early_frac_running = frac_req;
		early_frac_eff_running = frac;
		early_floor_running = floor;
		// The settings record (run 38): one line per channel naming
		// what a bench log's timing windows ran under.
		printf("video: settings record: %dx%d@%d %s strips %d early requested %d "
		       "effective %d floor %d per mille whole-row %d, %d kbps "
		       "max-exp %u us antiflicker %d Hz 3dnr %d\n",
		       width, height, src_fps, early_variant_running, nstrips,
		       frac_req, frac, floor, nstrips == 1 ? early_row : 0, kbps,
		       image_max_exposure_us, image_antiflicker_hz(),
		       cfg_get("cam_3dnr_strength", 1));
	}
	if (request_buffers(capture_fd, CAPTURE, MMAP)) return -1;
	for (unsigned int i = 0; i < BUFFERS; i++) {
		struct v4l2_plane p[PLANES] = {0};
		struct v4l2_buffer b = buffer(CAPTURE, MMAP, i, PLANES, p);
		if (checked(capture_fd, VIDIOC_QUERYBUF, &b, "camera QUERYBUF")) return -1;
		for (unsigned int j = 0; j < PLANES; j++) {
			struct v4l2_exportbuffer x = {
				.type = CAPTURE, .index = i, .plane = j,
				.flags = O_CLOEXEC | O_RDWR,
			};
			if (checked(capture_fd, VIDIOC_EXPBUF, &x, "camera EXPBUF")) return -1;
			camera[i][j].fd = x.fd;
			camera[i][j].size = p[j].length;
		}
		if (nmarks) {
			camera_y_size[i] = p[0].length;
			camera_y[i] = mmap(NULL, p[0].length, PROT_READ | PROT_WRITE, MAP_SHARED,
					   capture_fd, p[0].m.mem_offset);
			if (camera_y[i] == MAP_FAILED) { camera_y[i] = NULL; return create_fail("camera mmap"); }
		}
		if (queue_camera(i)) return create_fail("camera QBUF");
	}
	for (int k = 0; k < nstrips; k++)
		if (encoder_create(k, encoder_path, &cf, strip_kbps(kbps, k))) return -1;

    capture_lag_us=ar9311_capture_lag_us();
    venc_kbps=kbps; venc_fps=src_fps;
    submitted=received=returned=captured=0;
    last_capture_us=0; channel_start_us=mono_us();
    out_strip=0;
    early_n=early_past=0; memset(early_wait_us,0,sizeof(early_wait_us));   // this channel's own
    enc_timing_reset();   // ditto: no submits or aggregates carried over
    enabled=1; warmup=8; progress=mono_us();
    if (nstrips == 1)
        printf("video: AR9311 DMA-BUF encoder %dx%d@%d %dkbps, %d slices a picture, %s (sweep %d pictures, gop %d), capture stamps %u us late\n",
               width,height,src_fps,kbps,slices>1?slices:1,ir_on?"intra refresh by CTU rows":"periodic keyframes",ir_period_used,ir_on?0:src_fps,capture_lag_us);
    else {
        char rows[64]; int at=0;
        for (int k=0;k<nstrips;k++) at+=snprintf(rows+at,sizeof(rows)-(size_t)at,"%s%u",k?"/":"",strip[k].h);
        printf("video: AR9311 DMA-BUF encoders %dx%d@%d %dkbps in %d strips of %s rows (%u past each join), %s (sweep %d pictures, gop %d), capture stamps %u us late\n",
               width,height,src_fps,kbps,nstrips,rows,strip_ov,
               !ir_on?"periodic keyframes":ir_columns?"intra refresh by CTU columns":"intra refresh by CTU rows",ir_period_used,ir_on?0:src_fps,capture_lag_us);
    }
    return 0;
}
int venc_start(void) {
    enum v4l2_buf_type ct=CAPTURE,ot=OUTPUT;
    // A STREAMON the front end refuses in the scaler 540p is
    // create_fail's: torn down, -1, and the read
    // loop falls back. Other modes exit there, as before.
    if (checked(capture_fd,VIDIOC_STREAMON,&ct,"camera STREAMON")) return -1;
    capture_running=1;
    for (int k=0;k<nstrips;k++) {
        if (checked(strip[k].fd,VIDIOC_STREAMON,&ot,"encoder OUTPUT STREAMON")) return -1;
        strip[k].output_running=1;
        if (checked(strip[k].fd,VIDIOC_STREAMON,&ct,"encoder CAPTURE STREAMON")) return -1;
        strip[k].encoder_running=1;
    }
    venc_running=shared.venc_running=1;
    return 0;
}
void venc_stop_destroy(void) {
    pthread_mutex_lock(&venc_mtx);
    cleanup();
    pthread_mutex_unlock(&venc_mtx);
}
void venc_input_enable(int on) { enabled=on; }
// Where the slice starting at `at` ends: at the start code of the next VCL NAL
// unit after its own (the parameter sets before it are part of it), or at the
// picture's end.
static size_t slice_end(const uint8_t *d, size_t len, size_t at) {
    int vcl = 0;
    for (size_t i = at; i + 3 < len; i++) {
        if (d[i] || d[i + 1] || d[i + 2] != 1) continue;
        const size_t start = i > at && !d[i - 1] ? i - 1 : i;
        if (((d[i + 3] >> 1) & 0x3f) < 32) {
            if (vcl) return start;
            vcl = 1;
        }
        i += 2;
    }
    return len;
}
static int next_slice(uint8_t *dst, uint32_t room, vframe *out) {
    const size_t end = slice_end(pic.data, pic.len, pic.at), n = end - pic.at;
    if (n > room) { errno = EMSGSIZE; return recover("encoded slice exceeds packet capacity"); }
    memcpy(dst, pic.data + pic.at, n);
    const int done = end >= pic.len;
    out->len = (uint32_t)n; out->type = pic.key; out->pts = pic.pts;
    // In strips the picture ends with its last one.
    out->frame_end = done && pic.strip == (unsigned)nstrips - 1;
    out->strip = nstrips > 1;
    out->strip_ov = nstrips > 1 ? (int)strip_ov : 0;
    pic.at = end;
    if (done) pic.on = 0;
    return 1;
}
// The camera and the encoder's input are serviced first on every call, a
// picture's slices still to go or not: handing four slices out one by one
// (each waits for the radio) used to hold the next picture's encode back, by
// 18 ms at times.
// A finished picture (or the next strip) from its encoder, its first slice
// into dst: 1, or 0 when none is ready.
static int take_coded(uint8_t *dst,uint32_t room,vframe *out) {
    struct strip *s=&strip[out_strip];
    struct v4l2_plane p[1]={0};
    struct v4l2_buffer b=buffer(CAPTURE,MMAP,0,1,p);
    if(xioctl(s->fd,VIDIOC_DQBUF,&b)) return errno==EAGAIN ? 0 : recover("coded DQBUF");
    const uint64_t out_us=mono_us();   // coded out, before the copy below
    const uint64_t stamp_us=(uint64_t)b.timestamp.tv_sec*1000000+b.timestamp.tv_usec;
    if(b.index>=BUFFERS || p[0].bytesused>s->coded[b.index].size ||
       p[0].bytesused<=p[0].data_offset || (b.flags&V4L2_BUF_FLAG_ERROR)) {
        errno=EIO; return recover("encoded frame");
    }
    pic.len=p[0].bytesused-p[0].data_offset; pic.at=0;
    if(pic.len>pic.size) {
        uint8_t *d=realloc(pic.data,pic.len);
        if(!d) { errno=ENOMEM; return recover("coded picture copy"); }
        pic.data=d; pic.size=pic.len;
    }
    memcpy(pic.data,(const uint8_t *)s->coded[b.index].data+p[0].data_offset,pic.len);
    pic.key=(b.flags&V4L2_BUF_FLAG_KEYFRAME)?1:0;
    // Row 0's capture, as the stamps of the HiSilicon backend are: the
    // capture driver stamps its buffers when it hands them over.
    pic.pts=stamp_us-capture_lag_us;
    if(xioctl(s->fd,VIDIOC_QBUF,&b)) return recover("coded requeue");
    // A picture's strips in order, all of one capture: a strip of another
    // would show two moments on the ground's screen at once.
    if(out_strip && pic.pts!=out_pts) { errno=EIO; return recover("strips out of step"); }
    out_pts=pic.pts; pic.strip=out_strip;
    out_strip=(out_strip+1)%(unsigned)nstrips;
    pic.on=1;
    if(!out_strip) { received++; left_frames=submitted-received; }
    enc_timing_out(pic.strip,stamp_us,out_us,!out_strip);
    progress=mono_us();
    return next_slice(dst,room,out);
}
// A camera buffer to encoder k: the whole of it, or strip k's rows of each
// plane (the chroma planes' rows half as many).
static int submit_camera(unsigned index, struct timeval stamp, int k) {
    const struct strip *s=&strip[k];
    struct v4l2_plane p[PLANES]={0};
    struct v4l2_buffer b=buffer(OUTPUT,DMABUF,index,PLANES,p);
    b.timestamp=stamp;
    for(unsigned j=0;j<PLANES;j++) {
        p[j].m.fd=camera[index][j].fd;
        p[j].length=p[j].bytesused=camera[index][j].size;
        if(nstrips>1) {
            p[j].data_offset=(j?s->y/2:s->y)*c_stride[j];
            p[j].bytesused=p[j].data_offset+(j?(s->h+1)/2:s->h)*c_stride[j];
        }
        if(crop_x) {
            p[j].data_offset+=j?crop_x/2:crop_x;
            p[j].bytesused=p[j].data_offset+(j?(s->h+1)/2:s->h)*c_stride[j];
        }
    }
    const uint64_t submit_us=mono_us();
    if(xioctl(s->fd,VIDIOC_QBUF,&b)) return recover("encoder DMA-BUF QBUF");
    enc_timing_submit(k,(uint64_t)stamp.tv_sec*1000000+stamp.tv_usec,submit_us);
    held[index]|=1u<<k;
    if(!k) { submitted++; left_frames=submitted-received; }
    return 0;
}
// The landing buffer's strips whose rows are in, each to its encoder - all of
// them (force) once a newer buffer has come. Then the buffer is done waiting.
static int release_landed(int force) {
    const uint64_t st=(uint64_t)waiting_stamp.tv_sec*1000000+waiting_stamp.tv_usec;
    while(waiting>=0 && waiting_next<nstrips) {
        const int k=waiting_next;
	// A strip submitted before its mark landed (a newer buffer arrived
	// first) is a forced submit: counted, not silent.
	if (force && k<nmarks && !early_landed((unsigned)waiting,k)) early_forced[k]++;
        if(!force && k<nmarks && !early_landed((unsigned)waiting,k)) return 0;
        const uint64_t now=mono_us();
        if(k<nmarks) early_wait_us[k]+=now>st?now-st:0;
        if(submit_camera((unsigned)waiting,waiting_stamp,k)) return -1;
        waiting_next++;
    }
    if(waiting<0) return 0;
    waiting=-1;
    if(nmarks && ++early_n%300==0) {
        if(nstrips==1)
            printf("video: early start at row %d: %u pictures, released %.2f ms after the stamp on average, "
                   "%u already past it at hand-over\n",early_row,early_n,early_wait_us[0]/1000.0/early_n,early_past);
        else {
            char at[64]; int n=0;
            for(int k=0;k<nstrips;k++) n+=snprintf(at+n,sizeof(at)-(size_t)n,"%s%.2f",k?"/":"",early_wait_us[k]/1000.0/early_n);
            printf("video: strips released %s ms after the stamp on average (%u pictures), "
                   "%u already past their first at hand-over, forced submits %u/%u/%u/%u\n",at,early_n,early_past,
                   early_forced[0],early_forced[1],early_forced[2],early_forced[3]);
        }
        early_n=0; early_past=0; memset(early_wait_us,0,sizeof(early_wait_us));
        memset(early_forced,0,sizeof(early_forced));
    }
    return 0;
}
static int get_frame(uint8_t *dst,uint32_t room,vframe *out) {
    video_strips_lapse();
    struct v4l2_plane p[PLANES]={0};
    struct v4l2_buffer b;
    // Back to the camera once every encoder has done with it - and none of
    // its strips is still to go (the landing buffer).
    for(int k=0;k<nstrips;k++) {
        memset(p,0,sizeof(p)); b=buffer(OUTPUT,DMABUF,0,PLANES,p);
        while(xioctl(strip[k].fd,VIDIOC_DQBUF,&b)==0) {
            if(b.index>=BUFFERS || !(held[b.index]>>k&1) || (b.flags&V4L2_BUF_FLAG_ERROR)) {
                errno=EIO; return recover("encoder source return");
            }
            held[b.index]&=~(1u<<k);
            if(!held[b.index] && waiting!=(int)b.index) {
                if(give_back(b.index)) return recover("camera QBUF");
                returned++;
            }
            progress=mono_us();
            memset(p,0,sizeof(p)); b=buffer(OUTPUT,DMABUF,0,PLANES,p);
        }
        if(errno!=EAGAIN) return recover("source DQBUF");
    }
    for(unsigned i=0;requeue && i<BUFFERS;i++)
        if((requeue>>i&1) && mono_us()>=landed_at[i]) {
            requeue&=~(1u<<i);
            if(queue_camera(i)) return recover("camera QBUF");
        }
    if(!pic.on) {
        int r=take_coded(dst,room,out);
        if(r) return r;
    }
    memset(p,0,sizeof(p)); b=buffer(CAPTURE,MMAP,0,PLANES,p);
    if(xioctl(capture_fd,VIDIOC_DQBUF,&b)==0) {
        captured++; last_capture_us=mono_us();
        if(b.index>=BUFFERS || held[b.index] || (b.flags&V4L2_BUF_FLAG_ERROR)) {
            errno=EIO; return recover("camera buffer");
        }
        unsigned index=b.index;
        landed_at[index]=(uint64_t)b.timestamp.tv_sec*1000000+b.timestamp.tv_usec+land_us;
        if(warmup || !enabled) {
            // Dropped before encode. Counted where Ring Cap holds the
            // pause (its busy bit), for the 5 s line's fps cost.
            if(!warmup && (__atomic_load_n(&busy, __ATOMIC_RELAXED) & BUSY_RING_CAP))
                __atomic_add_fetch(&ringcap_dropped_capture, 1, __ATOMIC_RELAXED);
            if(give_back(index)) return recover("camera QBUF");
            if(warmup && !--warmup && ar9311_controls_start()) {
                errno=EIO; return recover("camera automatic controls");
            }
            progress=mono_us();
        } else {
            // One landing at a time; a newer one sends the older's strips on.
            // A buffer done with by every encoder while it waited (an early
            // strip back before the next went in) goes back once it is done.
            if(waiting>=0) {
                const int w=waiting;
                if(release_landed(1)) return -1;
                if(!held[w]) { if(give_back((unsigned)w)) return recover("camera QBUF"); returned++; }
            }
	    // Its first mark already gone at hand-over: with early marks
	    // this is the capture DQBUF lagging the mark row, not an error
	    // (at last-row marks it should not happen).
            if(nmarks && early_landed(index,0)) early_past++;
            waiting=(int)index; waiting_stamp=b.timestamp; waiting_next=0;
        }
    } else if(errno!=EAGAIN) return recover("camera DQBUF");
    if(waiting>=0) {
        const int w=waiting;
        if(release_landed(0)) return -1;
        if(waiting<0 && !held[w]) { if(give_back((unsigned)w)) return recover("camera QBUF"); returned++; }
    }
    if(!warmup && ar9311_controls_alive()) { errno=EIO; return recover("camera controller exited"); }
    if(pic.on) return next_slice(dst,room,out);
    if(mono_us()-progress>5000000) {
        // Name the stall: which stage stopped. captured=0 is the
        // sensor/VI never delivering (binning mode not producing
        // frames, or the VIF not recognising its lines);
        // captured>0 submitted=0 is buffers arriving but never
        // released to an encoder (warmup/enabled/early marks);
        // submitted>0 received=0 is the encoder never outputting;
        // otherwise it flowed and stopped.
        const char *stage = !captured ? "no capture frames (sensor/VI no delivery)"
            : !submitted ? "capture frames but none submitted (warmup/enabled/early marks)"
            : !received ? "submitted but encoder never output"
            : "flowed then stopped";
        unsigned held_mask = 0;
        for (unsigned i = 0; i < BUFFERS; i++) held_mask |= held[i];
        fprintf(stderr, "video: stall %dx%d: %s - captured %lu submitted %lu received %lu "
                "returned %lu, warmup %d enabled %d waiting %d/%d nmarks %d held 0x%x, "
                "channel age %.1f s, last capture %.1f s ago\n",
                width, height, stage, captured, submitted, received, returned,
                warmup, enabled, waiting, waiting_next, nmarks, held_mask,
                (mono_us()-channel_start_us)/1e6,
                last_capture_us ? (mono_us()-last_capture_us)/1e6 : -1.0);
        errno=ETIMEDOUT; return recover("camera/encoder stalled");
    }
    return 0;
}
int stream_get(uint8_t *dst,uint32_t room,vframe *out,int timeout_ms) {
    uint64_t until=mono_us()+(uint64_t)timeout_ms*1000;
    int r=0;
    pthread_mutex_lock(&venc_mtx);
    while(venc_running) {
        r=get_frame(dst,room,out);
        if(r || mono_us()>=until) break;
        struct pollfd pf[1+STRIPS_MAX]={{capture_fd,POLLIN,0}};
        for(int k=0;k<nstrips;k++) pf[1+k]=(struct pollfd){strip[k].fd,POLLIN,0};
        // 0.2 ms while a buffer waits for its rows to land, else 2 ms
        struct timespec ts={0,waiting>=0 || requeue?200000:2000000};
        if(ppoll(pf,(nfds_t)(1+nstrips),&ts,NULL)<0 && errno!=EINTR) { r=recover("video poll"); break; }
    }
    pthread_mutex_unlock(&venc_mtx);
    return r;
}
void tune_poll(void) { }
// Focus Mode (the goggle's ch0_focus_en: 0 Auto, 1 On, 2 Off): the picture's
// outer quarters coded 6 QP coarser than its centre (fpvOS Wave5 0041's side
// QP, the rate control keeping the picture's size), so the centre gets the
// bits; in Auto with a poor link (MCS under 1), as the Lite's ROI (its roi=2,
// video/encoder.c; KA_FOCUS_QP another offset, 1-25). New encoders start
// without it (venc_create).
void roi_update(int on) {
    if (!ar9311_side_qp || !venc_running) return;
    static int side = -1;
    if (side < 0) { side = env_int("KA_FOCUS_QP", 6); side = side < 1 ? 1 : side > 25 ? 25 : side; }
    const int mode = cfg_get("ch0_focus_en", 0);
    const int want = mode == 1 || video_race_focus() || (mode == 0 && on && radio_mcs() < 1) ? side : 0;
    if (want == side_qp_now) return;
    for (int k = 0; k < nstrips; k++)
        if (strip[k].fd >= 0 && set_control(strip[k].fd, V4L2_CID_WAVE5_SIDE_QP, want)) {
            perror("video: focus (encoder side QP)");
            return;
        }
    side_qp_now = want;
    if (want) printf("video: focus on: the sides %d QP coarser\n", want);
    else puts("video: focus off");
}
int video_low_delay_lines(void) { return 0; }
// The air-side times and the radio clock at encoder out, to 1/256 ms
// (KA_FEAT_LATINFO, KA_FEAT_APCLOCK): the capture stamps are row 0's capture
// by the measured timing (ar9311_capture_lag_us), so the ground reads them on
// its own clock as on the Lite.
int lat_info(void) { static int v = -1; if (v < 0) v = env_int("KA_LATINFO", 1) != 0; return v; }
int video_tune_armed(void) { return 0; }
int video_tune_pwr(void) { return -1; }   // no tune file here: the chosen TX power
int video_tune_pathb(void) { return 1; }  // and both TX paths, as in flight
int video_tgt_fps(void) { return fps; }
int video_kbps(void) { return venc_kbps; }
// Before the first channel, what the setting asks for: a refused control
// takes the bit back with the next header.
// The power levels too (150, 200 and 316 mW, and their AUTO): the ground
// offers them, and the P1 holds anything above its 23 dBm there (radio/power.c).
// And the flight controller's IMU where it is polled (--imu: no IMU on the
// P1's camera), as the Lite+ says it.
uint8_t video_features(void) {
    return (uint8_t)((lat_info() ? KA_FEAT_LATINFO | KA_FEAT_APCLOCK : 0) |
                     (radio_bw40_enabled()?KA_FEAT_MAXBW:0) |
                     (ir_wanted() && ir_kernel ? KA_FEAT_INTRA_REFRESH : 0) |
                     (fc_imu ? KA_FEAT_FC_IMU : 0) | KA_FEAT_PWRLVL);
}
void set_venc_bitrate(int f,int kbps,int reason) {
    (void)f; (void)reason;
    kbps=kbps<128?128:kbps>40000?40000:kbps;   // the encoder's own range, as the Lite's; radio_tgt_bitrate keeps to the link and the goggle's cap
    pthread_mutex_lock(&venc_mtx);
    if(venc_running && kbps!=venc_kbps) {
        int bad=0;
        for(int k=0;k<nstrips && !bad;k++) bad=set_control(strip[k].fd,V4L2_CID_MPEG_VIDEO_BITRATE,strip_kbps(kbps,k)*1000);
        if(bad) recover("encoder bitrate");
        else venc_kbps=kbps;
    }
    pthread_mutex_unlock(&venc_mtx);
}
void video_set_bitrate(int kbps) { set_venc_bitrate(0,kbps,0); }
void venc_down(int reason) { set_venc_bitrate(0,venc_kbps*8/10,reason); }
void video_scale_bitrate(int num,int den) {
    if(den>0 && (fc_bitmap&4)) set_venc_bitrate(0,venc_kbps*num/den,2);
}
void video_enable_idr(int on) {
    pthread_mutex_lock(&venc_mtx);
    // Every strip: the ground decodes each on its own. Run 48:
    // logged - with intra refresh a keyframe is only ever this
    // request, and the bench log could not prove one landed
    // (the Lite backend already logs it).
    if (on && venc_running)
        printf("video: keyframe asked for by the ground (%d strips)\n", nstrips);
    for(int k=0;on && venc_running && k<nstrips;k++)
        if(set_control(strip[k].fd,V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,0)) { recover("encoder keyframe"); break; }
    pthread_mutex_unlock(&venc_mtx);
}
// KA_CMD_STRIPS (and the link going down: 0): taken at the next channel,
// which this asks the read loop for, between pictures.
// After a link lost, strips are the next ground's to ask for (KA_CMD_STRIPS):
// a stock goggle cannot join them. The count is kept, so the channel every
// link-up starts (the ground's "start the video") is in strips again, and a
// kestrel-gnd asking the same (at an info, which says whole pictures until it
// has) needs no other; a link where no ground asks for them goes back to
// whole pictures 4 s on (video_strips_lapse), 8 s once a kestrel-gnd has
// sent a command of its own (one comes in its handshake): it asks at its
// first info after its own link-up, up to ~5 s in.
static volatile int strips_unasked, strips_kestrel;
static volatile uint64_t strips_lapse_at;
void video_set_strips(int n) {
    // The mode's own most (4, 540p included): an ask above it is
    // clamped to the info's M, not a channel to remake at every ask.
    n=n<2?1:n>strips_max()?strips_max():n;
    /*
     * This runs on ground.c's rx_thread; venc_create() runs on video.c's
     * read_thread. Read nstrips/venc_running and publish strips_wanted /
     * venc_recreate under venc_mtx, or a strips command landing
     * mid-venc_create reads a stale count (missed recreate) or the
     * previous channel's (spurious recreate). volatile alone does not
     * order the two writes.
     */
    pthread_mutex_lock(&venc_mtx);
    {
        const int was=strips_wanted>1?strips_wanted:1, again=strips_unasked;
        const int runs=venc_running?nstrips:was;
        strips_wanted=n;
        strips_unasked=0;
        strips_lapse_at=0;
        // A new channel only for another count than the encoder runs.
        if(n==runs) {
            if(again && n>1) printf("video: strips asked for again - kept\n");
            pthread_mutex_unlock(&venc_mtx);
            return;
        }
        if(n>1) printf("video: strips %d asked for (was %d)\n",n,runs);
        else printf("video: whole pictures again (was %d strips - a whole-picture DVR recording or a stock ground)\n",runs);
        if(venc_running) {
            __sync_synchronize();
            venc_recreate=1;
        }
    }
    pthread_mutex_unlock(&venc_mtx);
}
/* The early-strip fraction, live from the ground (VIDEO > Early Strip,
 * KA_CMD_EARLY_STRIP_FRAC). The marks are computed in venc_create(), so a
 * change to a running channel recreates it between pictures, as a Strips
 * change does; a change that arrives before the channel runs is just kept
 * for the create. The same clamp as early_strip_frac(), so a value the
 * menu cannot offer is honoured as the nearest one it could.
 * Runs on ground.c's rx_thread; venc_create() runs on video.c's
 * read_thread: publish under venc_mtx, as video_set_strips() does. */
void video_set_early_strip_frac(int frac) {
    frac = early_frac_clamp(frac);
    pthread_mutex_lock(&venc_mtx);
    {
        const int runs = venc_running ? early_frac_running : -1;
        early_frac_set = frac;
        if (venc_running && frac != runs) {
            printf("video: early strip fraction %d per mille (was %d) - channel recreated\n",
                   frac, runs);
            __sync_synchronize();
            venc_recreate = 1;
        }
    }
    pthread_mutex_unlock(&venc_mtx);
}
void video_strips_link(int up) {
    if(!up) {
        if(strips_wanted>1) strips_unasked=1;
        strips_lapse_at=0;
    } else if(strips_unasked) {
        strips_kestrel=0;
        strips_lapse_at=mono_us()+4000000;
    }
}
void video_strips_kestrel_ground(void) {
    if(strips_unasked && strips_lapse_at && !strips_kestrel) {
        strips_kestrel=1;
        strips_lapse_at+=4000000;
    }
}
static void video_strips_lapse(void) {
    if(!strips_lapse_at || mono_us()<strips_lapse_at) return;
    strips_lapse_at=0;
    if(!strips_unasked) return;
    strips_unasked=0;
    strips_wanted=1;
    printf("video: no ground asked for strips on this link - whole pictures again\n");
    if(venc_running && nstrips>1) venc_recreate=1;
}
void video_strips(int *now,int *max) {
    // Whole pictures while a new link's ground has not asked, so that it does.
    // The most is the mode's (4, strips_max): the info's
    // strips=N/M, so the ground asks for what this mode runs.
    *max=strips_max();
    *now=strips_unasked?1:venc_running?nstrips:(strips_wanted>1?strips_wanted:1);
    if(*now>*max) *now=*max;
}
