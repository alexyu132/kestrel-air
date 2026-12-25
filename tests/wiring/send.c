// The air unit's send path as it runs - video.c, ring.c, stats.c, client.c - on
// a radio library that takes, refuses or cuts what it is told to: that a strip
// goes out in the call it should, that the radio's queue is asked for after it
// and read against what of it was queued, and that the 5 s line counts what the
// radio refused, strips or whole pictures; and, with Ring Cap pausing the input,
// that the read thread's steps of the rate keep their distance whichever of them
// comes. The rules themselves have tests of their own (test_chipsample). video.c is
// taken in whole, for its clock of those steps. Nothing is counted over a time
// slept, only until enough of it has been: a loaded machine makes this slower, not
// wrong.
#include "stubs.h"
#include "../../src/video/video.c"
#include "arlink.h"
#include <errno.h>
#include <pthread.h>
#include <sys/wait.h>
#include <time.h>

app_state shared;
volatile uint32_t radio_total_video_send;
#define TGT_KBPS 12000
#define LIM      38400          // the backlog the rate is trimmed at: 1.5 pictures of it at 60 fps
#define PIECE    10240          // the library's own largest write

// ---- strips out of the encoder: one every 4 ms, 12000-odd bytes and 25000-odd in turn
static volatile unsigned got;
static volatile int stepping;                  // the rate moves (else: a fixed one)
static volatile int whole;                     // one-slice pictures, no strips
static volatile int input_on = 1, in_pipe;     // the encoder's input, and what it still holds
static volatile int pipe_slices = 14;
static volatile unsigned passes;               // of the read thread since its last step
static volatile int pipe_us = 25000;           // ...and gives a slice of each time
static volatile int keyframes;                 // (Ring Cap drops an old picture whole, but no keyframe)
int stream_get(uint8_t *dst, uint32_t room, vframe *out, int timeout_ms) {
    (void)timeout_ms;
    passes++;
    if (!input_on && in_pipe <= 0) { usleep(1000); return 0; }
    usleep(4000);
    if (!input_on) {                           // off: what it was at still comes, slowly
        in_pipe--;
        usleep((useconds_t)pipe_us);
    }
    static unsigned pic, strip;
    const uint32_t len = strip & 1 ? 25000 : 12000;
    if (len > room) return 0;
    memset(dst, 0x5a, len);
    out->type = keyframes; out->len = len; out->strip = !whole; out->strip_ov = whole ? 0 : 16;
    out->pts = mono_us() - 5000;
    out->frame_end = strip == 3;
    if (++strip == 4) { strip = 0; pic++; }
    got++;
    return 1;
}

// ---- the radio's library -------------------------------------------------------------
enum { TAKES, FAILS_HALF_WAY, REFUSES };
static volatile int radio = TAKES;
static volatile unsigned all_calls, one_calls, refused, refused_calls, slices_done;
static volatile uint32_t taken_of_slice;       // of the slice going out, by the radio
static uint32_t slice_left;
static arlink_write_cb told;
static void *told_arg;
static volatile int slow_us;                   // what each write takes
static volatile int stall, stall_at_climb;     // that many are held up; as the rate climbs
static int take(const uint8_t *p, uint32_t len, int back_to_back) {
    if (stall > 0) { stall--; usleep(80000); }
    else if (slow_us) usleep((useconds_t)slow_us);
    if (!slice_left) {                         // a packet starts: its header says how long
        uint32_t pl;
        memcpy(&pl, p + KA_PKT_START + KA_H_LEN, 4);
        slice_left = pl + KA_PKT_START + KA_HDR_LEN + p[KA_PKT_START + KA_H_EXT_LEN] + KA_TRAILER_LEN;
        taken_of_slice = 0;
        // Now and then the next slice is ready before this one is out.
        if (got % 5 == 0 && !stepping) for (const unsigned g = got; got == g;) usleep(200);
    }
    uint32_t took = 0;
    int stopped = 0;
    for (uint32_t at = 0; at < len; at += PIECE) {
        const uint32_t n = len - at < PIECE ? len - at : PIECE;
        if (!stopped && radio == FAILS_HALF_WAY && taken_of_slice + took >= PIECE) stopped = -ETIMEDOUT;
        if (!stopped && radio == REFUSES && at && back_to_back) stopped = -263;
        if (stopped) { if (stopped == -263) refused++; }
        else took += n;
        if (told) told(7, n, stopped ? stopped : (int32_t)n, 1000, told_arg);
    }
    refused_calls += stopped == -263;
    taken_of_slice += took;
    slice_left -= took;
    if (!took) slice_left = 0;                 // given up on
    if (!slice_left) slices_done++;
    return took ? (int)took : -1;
}
int arlink_socket_write_all(int fd, const void *b, uint32_t n, int t) { (void)fd; (void)t; all_calls++; return take(b, n, 1); }
int bb_socket_write(int fd, const void *b, uint32_t n, int t) { (void)fd; (void)t; one_calls++; return take(b, n, 0); }
int arlink_socket_on_write(int fd, arlink_write_cb cb, void *u) { (void)fd; told = cb; told_arg = u; return 0; }
int bb_host_connect(bb_host_t **h, const char *a, int p) { (void)a; (void)p; *h = (bb_host_t *)&told; return 0; }
int bb_dev_getlist(bb_host_t *h, bb_dev_list_t **l) { (void)h; static bb_dev_list_t one[1]; *l = one; return 1; }
int bb_dev_freelist(bb_dev_list_t *l) { (void)l; return 0; }
bb_dev_handle_t *bb_dev_open(bb_dev_t *d) { (void)d; return (bb_dev_handle_t *)&told; }
int bb_socket_open(bb_dev_handle_t *d, int s, uint32_t p, uint32_t f, bb_sock_opt_t *o) { (void)d; (void)s; (void)p; (void)f; (void)o; return 7; }
int bb_socket_read(int fd, void *b, uint32_t n, int t) { (void)fd; (void)b; (void)n; usleep((useconds_t)t * 1000); return 0; }
int bb_socket_close(int fd) { (void)fd; return 0; }
const char *arlink_version(void) { return "a stand-in (tests/wiring/send.c)"; }
int arlink_request(uint32_t c, const void *i, uint32_t n, void *o, uint32_t m, uint32_t *g, int t) { (void)c; (void)i; (void)n; (void)o; (void)m; (void)g; (void)t; return -1; }
int arlink_subscribe(int e, arlink_event_cb cb, void *u) { (void)e; (void)cb; (void)u; return 0; }

// ---- the radio's queue ----------------------------------------------------------------
static volatile int ahead;                     // of the slice, once it is in the queue
static volatile unsigned asked, asked_in_hand, asked_early, trims;
int radio_ringbuf_left(void) {
    static uint64_t last;
    const uint64_t now = mono_us();
    asked++;
    if (slices_done == 0 || slice_left) asked_in_hand++;
    // Another slice waiting: only where the last answer is getting old.
    if (got > slices_done && now - last < 60000) asked_early++;
    last = now;
    return ahead + (int)taken_of_slice;
}
// ---- the steps of the rate -------------------------------------------------------------
// The read thread's by why: each on the one clock (rate_pace), and while Ring Cap
// holds the input at least 100 ms after the last, by that clock's own times - but
// for the target's own fall (4).
// The three own trims (1) are told apart by what else can be at the time: own.
enum { OVERSIZED, BACKLOG, RELAY, OWN };
static volatile unsigned steps[8], steps_paused[8], unstamped, too_close, before_a_trip, waited, climb_ready;
static volatile unsigned own_paused[OWN];
static volatile int own;
static void step(int why, int kbps) {
    static uint64_t last;
    if (why == 5) { trims++; return; }         // the send thread's
    if (!stepping) return;
    const uint64_t at = rate_pace.last_us;
    if (at == last) unstamped++;
    if (ringcap.paused) {
        steps_paused[why]++;
        if (why == 1) own_paused[own]++;
        if (trim_owed && why != 4) before_a_trip++;     // (its own has cleared it by now)
        if (why == 6 && at - ringcap.pause_since_us > 1000) {
            waited++;
            if (passes > 50) climb_ready++;    // the climb's turn too, it counts 48
        }
        if (why != 4 && at - last < 100000) too_close++;
    }
    rate_pace.last_us = last = at - 1;         // told from one in the same microsecond
    steps[why]++;
    passes = 0;
    if (why == 3 && !ringcap.paused && stall_at_climb) stall = 12;
    venc_kbps = kbps < 5000 ? 5000 : kbps;
}
void set_venc_bitrate(int f, int kbps, int why) { (void)f; step(why, kbps); }
void venc_down(int why) { step(why, venc_kbps * 8 / 10); }

int radio_connected(void) { return 1; }
static volatile int tgt_kbps = TGT_KBPS;
int radio_tgt_bitrate(void) { return tgt_kbps; }
int radio_throughput(void) { return 45000; }
void radio_bytecap_rates(int *a, int *b, int *c) { if (a) *a = 45000; if (b) *b = TGT_KBPS; if (c) *c = TGT_KBPS; }
int radio_mcs(void) { return 8; }
int radio_reconnect_count(void) { return 0; }
static volatile int relay_vbuf;                // a relay's own backlog, 0: no relay
int radio_relay_mode(void) { return relay_vbuf > 0; }
int radio_relay_vbuf(void) { return relay_vbuf; }
int radio_relay_bb_left(void) { return 0; }
void radio_retx_snapshot(int *b, int *f) { *b = *f = 0; }
int radio_retx_too_many(void) { return 0; }
void radio_set_fps_coef(int c) { (void)c; }
int radio_bitrate_share(void) { return 0; }
void radio_link_fallback_off(void) {}
void radio_link_fallback_rung(int r) { (void)r; }
int radio_wireless_time(uint32_t *ms) { *ms = (uint32_t)(mono_us() / 1000); return 0; }
int frameclock_ap_us(uint64_t t, uint64_t *ap) { *ap = t; return 0; }
int frameclock_frame(double *p, double *f, unsigned *g) { (void)p; (void)f; (void)g; return -1; }
double frameclock_video_len_us(void) { return 0; }
int cfg_get(const char *k, int d) { return !strcmp(k, "ch0_fps") ? (stepping ? 120 : 60) : d; }   // (120: fc_bitmap is the test's)
int echo_is_on(void) { return 0; }
uint64_t echo_record_load(void) { return 0; }
void ground_link_event(void) {}
uint32_t imu_sei(uint8_t *d, uint32_t r, uint64_t p, uint16_t s) { (void)d; (void)r; (void)p; (void)s; return 0; }
int lat_info(void) { return 1; }
void roi_update(int o) { (void)o; }
void tune_poll(void) {}
int venc_create(int k) { venc_kbps = k; venc_fps = 60; return 0; }
int venc_start(void) { venc_running = 1; return 0; }
void venc_stop_destroy(void) { venc_running = 0; }
void venc_input_enable(int e) { if (input_on && !e) in_pipe = pipe_slices; input_on = e; }
uint8_t video_features(void) { return 0; }
int video_kbps(void) { return venc_kbps; }
int video_tgt_fps(void) { return 60; }
int video_send_stop(void) { return 0; }
void video_strips_link(int u) { (void)u; }

#define WAIT(c) do { for (int w_ = 0; w_ < 12000 && !(c); w_++) usleep(5000); CHECK(c); } while (0)
// Until what was set before it holds for every answer: the second one after it is
// given with the first one's trim done.
static void settle(void) {
    const unsigned a = asked;
    WAIT(asked >= a + 2);
    asked = asked_in_hand = asked_early = trims = 0;
}
// Of all the 5 s lines so far: the pieces, those refused, the calls that failed.
static void told_of(unsigned *pieces, unsigned *ref, unsigned *none, unsigned *failed) {
    *pieces = *ref = *none = *failed = 0;
    for (const char *l = log_text(); (l = strstr(l, "  pkt size:")); l++) {
        unsigned p = 0, r = 0, c = 0, n = 0, b = 0, f = 0;
        const char *e = strchr(l, '\n'), *at = strstr(l, ", pieces ");
        if (!at || !e || at > e) continue;
        if (sscanf(at, ", pieces %u: %u refused, %u cut, %u unanswered; calls: %u short, %u failed", &p, &r, &c, &n, &b, &f) != 6) continue;
        *pieces += p; *ref += r; *none += n; *failed += f;
    }
}

static int run(int batch, int one_slice) {
    char path[64];
    snprintf(path, sizeof path, "/tmp/ka-send-%d-%d-%d", batch, one_slice, (int)getpid());
    whole = one_slice;
    log_to(path);
    setenv("KA_WRITE_BATCH", batch ? "1" : "0", 1);
    setenv("KA_REPLY_PRIO", "-5", 1);
    CHECK(bbc_hello() > 0 && !bbc_open(&radio_video, 0, 3, 5, 0x800, NULL, NULL));
    CHECK(strstr(log_text(), "KA_REPLY_PRIO -5 IS NEITHER 0 NOR 31-49, TAKEN AS 31"));
    fps = src_fps = 60;
    CHECK(!video_start());

    // The queue short of the limit but for the slice just queued: no trim. (The
    // slice counted in, there would be one.)
    ahead = LIM - 500;
    settle();
    WAIT(asked >= 40 && slices_done > 50);
    CHECK(batch ? all_calls && !one_calls : one_calls && !all_calls);
    CHECK(!asked_in_hand);
    CHECK(asked_early * 10 <= asked);          // (one may land as it is being asked)
    CHECK(!trims);
    ahead = LIM + 500;
    WAIT(trims);
    // A slice that fails half way: what the radio has of it is in the figure.
    ahead = LIM - 500;
    radio = FAILS_HALF_WAY;
    settle();
    WAIT(asked >= 8);
    CHECK(!trims);
    // Pieces refused, in the 5 s lines: each, not a call's worth as one, and
    // however many of the windows they fell in.
    radio = REFUSES;
    ahead = 0;
    const unsigned done = slices_done;
    WAIT(slices_done >= done + 200 && (!batch || refused >= 100));
    radio = TAKES;
    unsigned pieces, ref, none, failed;
    for (int i = 0; i < 1200; i++) {
        told_of(&pieces, &ref, &none, &failed);
        if (pieces > 200 && none && failed && ref >= refused) break;
        usleep(50000);
    }
    CHECK(pieces > 200);
    CHECK(ref == refused);
    CHECK(batch ? refused > refused_calls : !refused);
    CHECK(none > 0 && failed > 0);
    CHECK(strstr(log_text(), batch ? "batch on, pieces " : "batch off, pieces "));
    CHECK(!strstr(log_text(), "  pkt size: no strips,") == !one_slice);
    if (bad) dprintf(2, "pieces %u, refused %u of %u, unanswered %u, failed %u\n", pieces, ref, refused, none, failed);
    unlink(path);
    return bad != 0;
}

// Ring Cap at its tightest and a radio that does not keep up: trips, pictures over
// the target's size, a backlog and the climb back, all at once, and now and then the
// target itself going down.
static int pace(void) {
    char path[64];
    snprintf(path, sizeof path, "/tmp/ka-pace-%d", (int)getpid());
    log_to(path);
    CHECK(bbc_hello() > 0 && !bbc_open(&radio_video, 0, 3, 5, 0x800, NULL, NULL));
    fps = src_fps = 60;
    CHECK(!video_start());
    WAIT(slices_done > 4);
    video_set_ring_cap(4);
    stepping = 1;
    // One kind of the own trims at a time (fc_bitmap: 2 the oversized, 8 the backlog
    // of 10 to 15), until each has come while the input was held. The target is where
    // the rate cannot go under (step()), so there is no climb between them.
    tgt_kbps = 5000;
    for (own = 0; own < OWN; own++) {
        fc_bitmap = own == OVERSIZED ? 2 : own == BACKLOG ? 8 : 0;
        keyframes = own != OVERSIZED;
        pipe_us = own == BACKLOG ? 1000 : 25000;   // all at once: a ring of ten and more
        relay_vbuf = own == RELAY ? 5000 * 128 / 60 * 3 / 2 : 0;
        for (int i = 0; i < 6000 && own_paused[own] < 4; i++) {
            slow_us = i / 80 % 2 ? 40000 : 0;      // 0.8 s it does not keep up, 0.8 s it does
            usleep(10000);
        }
        CHECK(own_paused[own] >= 4);
    }
    // The climb, in long pauses with nothing coming in, and trims owed by its side:
    // the radio is held up right after a step of it, so the trip's has to wait.
    own = 0;
    fc_bitmap = 0;
    relay_vbuf = 0;
    pipe_us = 0;
    pipe_slices = 2;
    tgt_kbps = TGT_KBPS;
    slow_us = 0;
    stall_at_climb = 1;
    WAIT(climb_ready >= 8 || before_a_trip);
    stall_at_climb = 0;
    pipe_slices = 14;
    keyframes = 0;
    pipe_us = 25000;
    fc_bitmap = 2;
    relay_vbuf = 0;
    for (int i = 0; i < 6000 && (steps[6] < 12 || steps[3] < 3 || steps[4] < 3); i++) {
        slow_us = i / 40 % 2 ? 40000 : 0;
        tgt_kbps = i % 50 < 3 ? 3000 : TGT_KBPS;    // under the least the rate goes to here
        usleep(10000);
    }
    CHECK(steps[6] >= 12 && steps[3] >= 3 && steps[4] >= 3);
    CHECK(!unstamped);
    CHECK(!too_close);
    CHECK(!before_a_trip);
    if (bad || getenv("KA_SHOW")) dprintf(2, "steps: climb %u (%u paused), target %u, own paused %u oversized %u backlog %u relay, trips %u (%u that waited, %u with the climb ready); %u off the clock, %u too close, %u before an owed trim\n",
                     steps[3], steps_paused[3], steps[4], own_paused[0], own_paused[1], own_paused[2], steps[6], waited, climb_ready, unstamped, too_close, before_a_trip);
    unlink(path);
    return bad != 0;
}

int main(void) {
    int st, failed = 0;
    for (int k = 0; k < 4; k++)
        if (!fork()) _exit(k < 3 ? run(k != 1, k == 2) : pace());
    while (wait(&st) > 0) failed |= st;
    dprintf(2, "send path: %s\n", failed ? "FAILED" : "ok: back to back, one at a time, without strips, and the rate's steps under Ring Cap");
    return failed != 0;
}
