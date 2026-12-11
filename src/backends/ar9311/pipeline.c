// Linux owns sensor clocks, reset, CSI, ISP and capture buffers. The launcher
// loads those drivers; this backend verifies the supported camera before use.
#include "camera/pipeline.h"
#include "camera/camlock_step.h"
#include "backends/ar9311/camera.h"
#include "camera/image.h"
#include <dirent.h>
#include <fcntl.h>
#include <stdlib.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int capture_w = 1920, capture_h = 1080;   // the mode the pipeline was made for

// The sensor the launcher found (KA_SENSOR, its driver's name): the P1 Air has
// an SC231AI (fpvOS sc231ai) or an NT99235 (ml-kernel nt99235) behind one
// device tree node. Its subdevice is named after its driver, "<driver> <bus>".
const char *camera_sensor_name(void) {
    static const char *name;
    if (!name) {
        const char *e = getenv("KA_SENSOR");
        name = e && *e && !strchr(e, '/') ? e : "sc231ai";
    }
    return name;
}

// Node lookup by sysfs name. The sensor's subdevice name is its
// driver's ("<driver> <bus>" expected), but on the real unit that
// exact form found 0 nodes (2026-12-10 device log) while ml-aed saw
// the SC231AI - so match the sensor case-insensitively, as a prefix
// or contained, and on failure log every name present (rate-limited
// per name) so the next bench names the actual convention instead
// of repeating "found 0".
static int sensor_name_match(const char *v, const char *name) {
    const size_t len = strlen(name);
    if (!strcasecmp(v, name)) return 1;
    if (!strncasecmp(v, name, len) && (v[len] == ' ' || v[len] == '-' || v[len] == '_'))
        return 1;
    // Contained, e.g. a bus-qualified or vendor-prefixed entity name.
    for (const char *s = v; *s; s++)
        if (!strncasecmp(s, name, len)) return 1;
    return 0;
}
int ar9311_node(const char *name, char *path, size_t size) {
    DIR *d = opendir("/sys/class/video4linux");
    struct dirent *e;
    int n = 0;
    char seen[512] = "";
    if (!d) {
        fprintf(stderr, "camera: /sys/class/video4linux unreadable (%m)\n");
        return -1;
    }
    const int sensor = !strcmp(name, camera_sensor_name());
    while ((e = readdir(d))) {
        char p[512], v[128];
        snprintf(p, sizeof(p), "/sys/class/video4linux/%s/name", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(v, sizeof(v), f)) {
            v[strcspn(v, "\r\n")] = 0;
            if (seen[0] && strlen(seen) < sizeof(seen) - 140)
                strncat(seen, ", ", sizeof(seen) - strlen(seen) - 1);
            if (strlen(seen) < sizeof(seen) - 140) {
                strncat(seen, e->d_name, sizeof(seen) - strlen(seen) - 1);
                strncat(seen, "=", sizeof(seen) - strlen(seen) - 1);
                strncat(seen, v, sizeof(seen) - strlen(seen) - 1);
            }
            if (!strcmp(v, name) || (sensor && sensor_name_match(v, name))) {
                if (snprintf(path, size, "/dev/%s", e->d_name) >= (int)size) n = 2;
                else n++;
            }
        }
        fclose(f);
    }
    closedir(d);
    if (n != 1) {
        static char last_name[64];
        static int last_n = -1;
        fprintf(stderr, "camera: expected one %s node, found %d\n", name, n);
        if (strcmp(last_name, name) || last_n != n) {
            snprintf(last_name, sizeof(last_name), "%s", name);
            last_n = n;
            fprintf(stderr, "camera: video4linux nodes present: %s\n",
                    seen[0] ? seen : "(none)");
        }
    }
    return n == 1 ? 0 : -1;
}
int camera_sensor_probe(void) { char p[128]; return ar9311_node(camera_sensor_name(), p, sizeof(p)); }

// The sensor's mode is chosen when its driver loads (fpvOS sc231ai's mode
// parameter): the capture chain behind it is brought up once and never torn
// down, so another mode is the camera drivers reloaded with it
// (ar9311-camera-load), with nothing of them open - the encoder stopped and
// the AE and AWB services paused, as app_set_sensor_res does first. The
// ISP's image settings are module and debugfs state: set again after.
static char loaded_mode[16];
// A driver without a mode parameter (nt99235) has one mode here: 1080p60.
static int sensor_mode(char *mode, size_t size) {
    char path[96];
    snprintf(path, sizeof(path), "/sys/module/%s/parameters/mode", camera_sensor_name());
    FILE *f = fopen(path, "r");
    int ok = f && fgets(mode, (int)size, f);
    if (f) fclose(f);
    if (ok) mode[strcspn(mode, "\r\n")] = 0;
    if (!f) {
        snprintf(path, sizeof(path), "/sys/module/%s", camera_sensor_name());
        if (access(path, F_OK) == 0) { snprintf(mode, size, "1080p60"); ok = 1; }
    }
    return ok ? 0 : -1;
}
int camera_pipeline_create(char sensor, short w, short h, char rate, int slices) {
    char p[128], want[16], cmd[64];
    (void)sensor; (void)slices;
    if (!((w == 1920 && h == 1080 && rate == 60) ||
          (w == 1280 && h == 720 && rate == 90) ||
          (w == 960 && h == 540 && rate == 60))) return -1;
    snprintf(want, sizeof(want), "%dp%d", h, rate);
    if (sensor_mode(loaded_mode, sizeof(loaded_mode))) loaded_mode[0] = 0;
    if (strcmp(loaded_mode, want)) {
        printf("camera: sensor mode %s -> %s, reloading the camera drivers\n",
               loaded_mode[0] ? loaded_mode : "?", want);
        fflush(stdout);  // stage marker before the reload script's own logs
        snprintf(cmd, sizeof(cmd), "ar9311-camera-load %s", want);
        if (system(cmd) != 0 || sensor_mode(loaded_mode, sizeof(loaded_mode)) ||
            strcmp(loaded_mode, want)) {
            fprintf(stderr, "camera: could not load the sensor in %s\n", want);
            return -1;
        }
        image_apply_all();
    }
    capture_w = w; capture_h = h;
    // The sensor subdevice node can lag the driver reload (async
    // registration) and its name convention on the real unit found 0
    // nodes while ml-aed saw the sensor (2026-12-10): retry briefly,
    // then proceed without it - timing/angle/VBLANK reads fail and
    // log, but video through ar-cvisp + the encoder must not stay
    // down because a subdevice node is missing. Those two are fatal.
    int tries = 0;
    while (tries < 50 && camera_sensor_probe()) { usleep(100000); tries++; }
    if (tries)
        printf("camera: sensor node appeared after %d00 ms of polling\n", tries);
    if (camera_sensor_probe()) {
        // Proven modes continue (video through ar-cvisp must not stay
        // down for a missing subdevice node). The binned 540p is
        // unproven and its failure signature is exactly this: graph
        // incomplete, encoder waiting forever. Fail it here so the
        // caller falls back to 1080p at once instead of stalling.
        if (w == 960 && h == 540) {
            fprintf(stderr, "camera: sensor node missing in 540p60 after reload - "
                            "capture graph incomplete, failing the mode\n");
            return -1;
        }
        fprintf(stderr, "camera: sensor node missing after reload - continuing, "
                        "timing/angle/camera-lock unavailable until it appears\n");
    }
    return ar9311_node("ar-cvisp", p, sizeof(p)) ||
        ar9311_node("C&M Wave5 VPU encoder", p, sizeof(p)) ? -1 : 0;
}
void camera_pipeline_destroy(void) { }
void camera_system_deinit(void) { }
// Rotate 180 (the goggle's Camera > Rotate, angle 1): the sensor's mirror and
// flip, fpvOS sc231ai's V4L2 controls, which it applies at each stream start
// too. Its Bayer phase stays in all four (bench 2026-11-04).
void camera_set_sensor_angle(int angle) {
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) return;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { perror(path); return; }
    struct v4l2_ext_control c[2] = {
        { .id = V4L2_CID_HFLIP, .value = angle != 0 }, { .id = V4L2_CID_VFLIP, .value = angle != 0 },
    };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 2, .controls = c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs)) {
        if (angle) fprintf(stderr, "camera: rotation: %s has no mirror and flip controls here (%m)\n",
                           camera_sensor_name());
    } else {
        printf("camera: sensor at %d degrees\n", angle ? 180 : 0);
    }
    close(fd);
}
void camera_set_low_delay_lines(int lines) { (void)lines; }
int camera_sensor_type(void) { return 0; } // No verified stock protocol sensor ID
int camera_sensor_angle_tuning(void) { return 0; }
void camera_capture_size(int *w, int *h) { *w = capture_w; *h = capture_h; }
int camera_has_864p120(void) { return 0; }
int camera_has_864p144(void) { return 0; }
// 720p90: fpvOS sc231ai's 720 rows at 90 fps, where the driver has them (its
// mode parameter comes with them). The goggle then names its 1280x720@120
// request 720p90, the rate it runs at, not the Ascent's 720p100. Once seen,
// kept: another mode unloads the driver for a moment (ar9311-camera-load),
// and the info sent then would take the 720p modes off the goggle's menu.
int camera_has_720p90(void) {
    static int seen;
    if (!seen) {
        char path[96];
        snprintf(path, sizeof(path), "/sys/module/%s/parameters/mode", camera_sensor_name());
        seen = access(path, F_OK) == 0;
    }
    return seen;
}
// 540p60: the whole array 2x2-binned at 60 (fpvOS sc231ai). The sensor
// reports 1920x540 - the output-width lie that pads the binned line to
// the ISP's one proven width (sc231ai-mode.h); the picture is the left
// 960 columns, cropped at the encoder. The
// mode parameter's existence says nothing about this mode - a driver with
// the 720p modes and no binned one has it too - so ask the sensor subdevice
// what it enumerates: fpvOS sc231ai lists every mode it has, whatever mode
// it is loaded in, each an exact size with its rates. Only an exact
// 1920x540 at 1/60 counts (the padded binned mode; a driver enumerating
// the old bare 960x540 is the pre-pad build, whose ISP never starts). Once seen, kept, as 720p90 above: another mode
// unloads the driver for a moment, and the info sent then would take the
// mode off the goggle's menu. Not seen is not latched - the drivers may
// not be loaded yet - so a driver without the mode is asked again at each
// info, an open and a few ioctls, as the readout below already is. Ours
// with KA_SENSOR: the binned mode is fpvOS sc231ai's alone - a sensor
// without a mode parameter (nt99235) runs 1080p60 alone and is never
// offered 540p, whatever its driver enumerates.
static void has540_why(const char *why) {
    static const char *last;
    if (why != last) {
        last = why;
        fprintf(stderr, "camera: 540p60 not announced: %s\n", why);
    }
}
int camera_has_540p60(void) {
    static int seen;
    if (seen) return 1;
    if (strcmp(camera_sensor_name(), "sc231ai")) {
        has540_why("sensor is not sc231ai");
        return 0;
    }
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) {
        has540_why("sensor subdevice node not found (see node list above)");
        return 0;
    }
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        has540_why("sensor subdevice open failed");
        return 0;
    }
    struct v4l2_subdev_mbus_code_enum code = {
        .pad = 0, .index = 0, .which = V4L2_SUBDEV_FORMAT_ACTIVE,
    };
    int found = 0;
    if (!ioctl(fd, VIDIOC_SUBDEV_ENUM_MBUS_CODE, &code)) {
        for (unsigned i = 0; i < 16 && !found; i++) {
            struct v4l2_subdev_frame_size_enum s = {
                .index = i, .pad = 0, .code = code.code,
                .which = V4L2_SUBDEV_FORMAT_ACTIVE,
            };
            if (ioctl(fd, VIDIOC_SUBDEV_ENUM_FRAME_SIZE, &s)) break;
            found = s.min_width == 1920 && s.max_width == 1920 &&
                    s.min_height == 540 && s.max_height == 540;
        }
        if (found) {
            found = 0;
            for (unsigned i = 0; i < 16 && !found; i++) {
                struct v4l2_subdev_frame_interval_enum iv = {
                    .pad = 0, .index = i, .code = code.code,
                    .width = 1920, .height = 540,
                    .which = V4L2_SUBDEV_FORMAT_ACTIVE,
                };
                if (ioctl(fd, VIDIOC_SUBDEV_ENUM_FRAME_INTERVAL, &iv)) break;
                found = iv.interval.numerator == 1 && iv.interval.denominator == 60;
            }
        }
    }
    close(fd);
    if (!found)
        has540_why("driver does not enumerate padded 1920x540@60 on mbus code 0");
    else
        printf("camera: 540p60 enumerated by %s at %s\n", camera_sensor_name(), path);
    seen = found;
    return seen;
}

// A line is the active width and the horizontal blanking at the pixel rate
// (SC231AI: 2240 / 151.2 MHz, 14.8 us in every mode - the binned 540p's
// blanking grows to keep the line that long), all read from the sensor's
// subdevice with the exposure the AE service last set.
static uint32_t frame_lines;   // rows + vertical blanking, as last read
static uint32_t frame_rows;    // rows, as last read (with frame_lines)

int ar9311_sensor_timing(uint32_t *line_ps, uint32_t *rows, uint32_t *exposure_lines) {
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) return -1;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0 };
    struct v4l2_ext_control c[4] = {
        { .id = V4L2_CID_PIXEL_RATE }, { .id = V4L2_CID_HBLANK }, { .id = V4L2_CID_EXPOSURE },
        { .id = V4L2_CID_VBLANK },
    };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 4, .controls = c };
    int ok = !ioctl(fd, VIDIOC_SUBDEV_G_FMT, &f) && !ioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) &&
             c[0].value64 > 0 && c[1].value >= 0 && c[2].value > 0 && f.format.height > 0;
    close(fd);
    if (!ok) return -1;
    *line_ps = (uint32_t)((f.format.width + (uint64_t)c[1].value) * 1000000000000ull / (uint64_t)c[0].value64);
    *rows = f.format.height;
    *exposure_lines = (uint32_t)c[2].value;
    frame_lines = f.format.height + (uint32_t)(c[3].value > 0 ? c[3].value : 0);
    frame_rows = f.format.height;
    return 0;
}

// The sensor's vertical blanking now, in lines; -1 when never read.
int ar9311_sensor_vblank(void)
{
    if (!frame_lines || !frame_rows) { return -1; }
    return (int)frame_lines - (int)frame_rows;
}

// Set the sensor's vertical blanking, in lines. The genlock/N3/camera-
// lock actuator: one line is ~14.8 us of frame period. The fpvOS sc231ai
// driver takes this while streaming (writable VBLANK, read back there);
// a driver without it (nt99235) refuses and the caller logs/faults.
// Ours with KA_SENSOR: the sensor the launcher found, as the timing read
// above.
int ar9311_sensor_set_vblank(int vblank)
{
    char path[128];
    if (vblank < 0 || ar9311_node(camera_sensor_name(), path, sizeof(path))) { return -1; }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { return -1; }
    struct v4l2_ext_control c = { .id = V4L2_CID_VBLANK, .value = vblank };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 1, .controls = &c };
    int rc = ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
    close(fd);
    return rc;
}

// The capture driver (fpvOS ar-cvisp) completes a buffer `depth` ticks after
// arming it and stamps it then. Measured (rows marked before each queue and
// timed as they were overwritten, 2026-11-04): at depth 1 the stamp comes as
// the frame starts landing - row 0 0.1 ms before it, row 1079 15.6 ms after,
// a row every 14.6 us; at depth 2 every row is in place, the last 1 ms before
// it. So row 0 is (depth - 1) frames and 0.1 ms before the stamp: 16.8 ms at
// 1080p60 with depth 2. (The time the ISP takes before a row lands is not in
// it: it is not measured, and short against a frame.)
uint32_t ar9311_capture_lag_us(void) {
    uint32_t line, rows, exp, depth = 0;
    FILE *f = fopen("/sys/module/ar_cvisp/parameters/depth", "r");
    if (f) { if (fscanf(f, "%u", &depth) != 1) depth = 0; fclose(f); }
    if (!depth || ar9311_sensor_timing(&line, &rows, &exp)) return 0;
    return (uint32_t)(((uint64_t)line * (depth - 1) * frame_lines + 500000) / 1000000) + 100;
}
// The sensor reading out the picture's rows, top to bottom: the line time
// above by the rows the subdevice reports - 16.0 ms at 1080p60, 8.0 ms in
// the binned 540p60 (540 lines of the same 14.8 us).
uint32_t camera_readout_us(void) {
    uint32_t line, rows, exp;
    return ar9311_sensor_timing(&line, &rows, &exp) ? 0 : (uint32_t)(((uint64_t)line * rows + 500000) / 1000000);
}

// Camera lock's actuator (camera/camlock.c): only the SC231AI's driver
// has a writable VBLANK. The NT99235's is read-only, so no lock there
// and camlock=1 is not advertised for it (ground/reports.c).
int camera_rate_settable(void) {
    return !strcmp(camera_sensor_name(), "sc231ai");
}

// Write the VBLANK for a frame period, clamped in lines to
// [nominal_vts/1.0135, nominal_vts + 60 us] (camlock_vblank_for: the
// binned 540p60's nominal VTS is still 1125 with 540 rows, so its
// fastest blanking here is 570, never the driver floor's 30). Defence
// in depth: the loop clamps the rate, this clamps the lines, the
// driver clamps its range and reads the write back.
int camera_set_frame_period_us(double period_us, int nominal_fps, int *vblank_out) {
    uint32_t line_ps, rows, exp;
    if (!camera_rate_settable() || nominal_fps <= 0) return -1;
    if (ar9311_sensor_timing(&line_ps, &rows, &exp)) return -1;
    const double line_us = (double)line_ps / 1e6;
    if (line_us <= 0) return -1;
    const int nominal_vts = (int)(1e6 / nominal_fps / line_us + 0.5);
    const int vblank = camlock_vblank_for(period_us, line_us, (int)rows, nominal_vts);
    if (vblank < 0) return -1;
    if (ar9311_sensor_set_vblank(vblank)) return -1;
    // Readback at this layer too: the timing read's VBLANK is the
    // driver's value, which its s_ctrl already verified in the sensor.
    if (ar9311_sensor_timing(&line_ps, &rows, &exp)) return -1;
    if (ar9311_sensor_vblank() != vblank) return -1;
    if (vblank_out) *vblank_out = vblank;
    return 0;
}
