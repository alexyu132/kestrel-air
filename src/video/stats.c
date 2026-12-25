// Per-stage timing of the video path, printed every 5 s (always on: a few
// lines per 5 s, cheap - it is what the ground's TDD-phase decision and the
// latency work read). capture (MPP PTS, CLOCK_MONOTONIC) -> out of the
// encoder -> the sender picks it up -> the radio has taken it (write
// acknowledged). Per-event radio/encoder chatter stays behind --bb-verbose
// (video_verbose in encoder.c and video.c).
#include "video/stats.h"

#include <errno.h>
#include <limits.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>

#include "camera/image.h"
#include "common/clock.h"
#include "imu/imu.h"
#include "radio/radio.h"
#include "video/video.h"
#include "video/ringcap.h"
#include "video/tdd_phase.h"
#include "video/bytecap.h"
#include "video/pktsize.h"
#include <pthread.h>

// --bb-verbose: where each slice spends its time on the air, every 5 s.
// capture (MPP PTS, CLOCK_MONOTONIC) -> out of the encoder -> the sender
// picks it up -> the radio has taken it (write acknowledged).
#define TSTAT 4096

// Two windows: the video threads write one while a thread of its own prints
// the other (tstat_hand_over). Printing is some 35 sorts and as many log lines;
// done by the send thread, as it was, a slice every 5 s waited behind it.
typedef struct { int first[TSTAT], last[TSTAT], queue[TSTAT], write[TSTAT], nf, nl, nq; uint64_t t0;
                int phase[TSTAT]; int nph; double phase_period_us;
                int strip_out[4][TSTAT]; int ns[4];
                int strip_queue[4][TSTAT], strip_write[4][TSTAT]; int nsq[4];
                int head_age[TSTAT], chip[TSTAT], depth[TSTAT]; int nha, nchip, ndepth;
                int eff_age[TSTAT], chip_age[TSTAT]; int neff, nchip_age;
                unsigned would8, would4;   // shadow cap trips (run 44)
                unsigned depth_hist[7];    // 0, 1, 2, 3, 4-7, 8-15, 16+
                int seq_first, seq_last;   // picture seq range (E2E join key, -1: none)
                // TDD phase buckets (run 64): per strip x 8
                // buckets count / sum(queue+write) / sum(write),
                // in-window vs gap aggregates, strip 0/3
                // 16-bucket phase histograms.
                unsigned tdd_n[4][TDD_BUCKETS];
                uint64_t tdd_qw[4][TDD_BUCKETS], tdd_w[4][TDD_BUCKETS];
                unsigned tdd_win_n[4], tdd_gap_n[4];
                uint64_t tdd_win_qw[4], tdd_gap_qw[4];
                unsigned tdd_hist[2][TDD_HIST16];
                double tdd_period_us, tdd_vlen_us;
                unsigned tdd_no_clock;
                // Queue Reorder shadow (run 66): strip-0 snapshots
                // this window. opp/queued/queue/realised samples for
                // percentiles; the gate counts beside them.
                int qr_opp[TSTAT], qr_queued[TSTAT], qr_queue[TSTAT], qr_real[TSTAT];
                int nqr, nqrq;
                unsigned qr_pics, qr_ge[5], qr_inflight_only, qr_chip_over;
                unsigned qr_ge1_chipok, qr_strip1_ge1, qr_trunc;
                // Byte Cap shadow (run 68): strip-0 snapshots
                // this window. eff-age / headline-bound picture
                // bytes / bound queue / bound scale samples for
                // percentiles; the grid bind counts beside them.
                int bc_eff[TSTAT], bc_bytes[TSTAT], bc_queue[TSTAT], bc_scale[TSTAT];
                int nbc_eff, nbc_bytes, nbc_queue, nbc_scale;
                unsigned bc_pics, bc_invalid, bc_bind[BYTECAP_CELLS];
                unsigned bc_stale_bound, bc_lost;
                // Packet-length counters (run 68, always on):
                // per-strip packet lengths, tail pieces, and
                // write time split by write count.
                int pkt_len[4][TSTAT]; int npkt[4];
                unsigned pkt_over[4];
                int pkt_tail[TSTAT]; int npkt_tail;
                int pkt_w1[TSTAT], pkt_w2[TSTAT]; int npkt_w1, npkt_w2;
                int users; } tstat_win;     // functions below that are in it now
static tstat_win win[2] = { { .seq_first = -1, .seq_last = -1 }, { .seq_first = -1, .seq_last = -1 } };
static tstat_win *cur = &win[0];               // the one being written
// Each function looks once, stays with what it found and is counted in it for
// as long: the printer starts on a window when nobody is left in it, so a video
// thread put off the CPU in the middle of a figure is waited for, not raced.
static tstat_win *win_enter(void) {
    for (;;) {
        tstat_win *const w = __atomic_load_n(&cur, __ATOMIC_SEQ_CST);
        __atomic_add_fetch(&w->users, 1, __ATOMIC_SEQ_CST);
        if (w == __atomic_load_n(&cur, __ATOMIC_SEQ_CST)) return w;
        __atomic_sub_fetch(&w->users, 1, __ATOMIC_SEQ_CST);     // handed over in between
    }
}
static void win_leave(tstat_win *const *w) { __atomic_sub_fetch(&(*w)->users, 1, __ATOMIC_SEQ_CST); }
#define TS_NOW __attribute__((cleanup(win_leave))) tstat_win *const w = win_enter()
#define ts (*w)

// The printed block, put together here and written out in one go, not through
// stdout: its lock is not held against a line somebody else has to say.
static char text[16384];
static size_t text_n;
static unsigned text_cut;                      // lines that did not fit
__attribute__((format(printf, 1, 2))) static void say(const char *fmt, ...) {
    va_list a;
    va_start(a, fmt);
    const size_t room = sizeof(text) - text_n;
    const int n = vsnprintf(text + text_n, room, fmt, a);
    va_end(a);
    if (n < 0) return;
    if ((size_t)n < room) text_n += (size_t)n;
    else { text[text_n] = 0; text_cut++; }     // not there at all, rather than half
}

// Whole lines at a time, at most PIPE_BUF: such a write into a pipe is not
// mixed with anyone else's.
static void text_out(void) {
    if (text_cut) {
        static const char cut[] = "video: LINES MISSING FROM THE BLOCK ABOVE, it did not fit\n";
        if (text_n > sizeof(text) - sizeof(cut)) {
            text_n = sizeof(text) - sizeof(cut);
            while (text_n && text[text_n - 1] != '\n') text_n--;
        }
        memcpy(text + text_n, cut, sizeof(cut) - 1);
        text_n += sizeof(cut) - 1;
    }
    for (size_t at = 0; at < text_n;) {
        size_t n = text_n - at;
        if (n > PIPE_BUF) {
            for (n = PIPE_BUF; n && text[at + n - 1] != '\n'; n--) {}
            if (!n) n = PIPE_BUF;
        }
        const ssize_t w = write(STDOUT_FILENO, text + at, n);
        if (w > 0) at += (size_t)w;
        else if (w < 0 && errno == EINTR) continue;
        else break;
    }
    text_n = 0;
    text_cut = 0;
}

static int cmp_int(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

static void tstat_line(const char *name, int *v, int n) {
    if (!n) return;
    qsort(v, n, sizeof(int), cmp_int);
    say("  %-26s n=%4d p10 %6.2f  med %6.2f  p90 %6.2f  p99 %6.2f ms\n", name, n, v[n / 10] / 1000.0,
           v[n / 2] / 1000.0, v[n * 9 / 10] / 1000.0, v[n * 99 / 100] / 1000.0);
}

void tstat_phase(uint64_t ap_us, double frame_period_us) {
    TS_NOW;
    if (frame_period_us <= 0) return;
    // Phase is only comparable within one frame period; a period change
    // (link re-formed) restarts the series rather than mixing phases.
    if (ts.phase_period_us && ts.phase_period_us != frame_period_us) ts.nph = 0;
    ts.phase_period_us = frame_period_us;
    if (ts.nph < TSTAT)
        ts.phase[ts.nph++] = (int)fmod((double)ap_us, frame_period_us);
}

void tstat_ring_sample(int depth, uint64_t head_age_us, int chip_bytes,
                       int64_t eff_age_us, int64_t chip_age_us) {
    TS_NOW;
    static const int bucket[] = {0, 1, 2, 3, 4, 4, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5};
    ts.depth_hist[depth < 16 ? bucket[depth < 0 ? 0 : depth] : 6]++;
    if (ts.ndepth < TSTAT) ts.depth[ts.ndepth++] = depth < 0 ? 0 : depth;
    if (ts.nha < TSTAT) ts.head_age[ts.nha++] = (int)head_age_us;
    if (chip_bytes >= 0 && ts.nchip < TSTAT) ts.chip[ts.nchip++] = chip_bytes;
    // Verdict terms (run 44): only where a fresh chip sample
    // made the eff age real; would-trip is the shadow count
    // of slices an 8/4 ms cap would have paused on.
    if (eff_age_us >= 0) {
        if (ts.neff < TSTAT) ts.eff_age[ts.neff++] = (int)eff_age_us;
        if (eff_age_us > 8000) ts.would8++;
        if (eff_age_us > 4000) ts.would4++;
    }
    if (chip_age_us >= 0 && ts.nchip_age < TSTAT)
        ts.chip_age[ts.nchip_age++] = (int)chip_age_us;
}

void tstat_qreorder_snap(int strip, uint64_t opp_us, uint32_t queued_bytes,
                         uint32_t inflight_bytes, int chip_bytes, int chip_ok,
                         int trunc) {
    TS_NOW;
    if (trunc) ts.qr_trunc++;
    if (strip == 1) {
        if (opp_us >= 1000) ts.qr_strip1_ge1++;
        return;
    }
    if (strip != 0) return;
    ts.qr_pics++;
    static const uint64_t ge[] = {250, 500, 1000, 2000, 4000};
    for (int i = 0; i < 5; i++) if (opp_us >= ge[i]) ts.qr_ge[i]++;
    if (!queued_bytes && inflight_bytes) ts.qr_inflight_only++;
    if (chip_bytes >= 0 && !chip_ok) ts.qr_chip_over++;
    if (opp_us >= 1000 && chip_ok) ts.qr_ge1_chipok++;
    if (ts.nqr < TSTAT) {
        ts.qr_opp[ts.nqr] = (int)opp_us;
        ts.qr_queued[ts.nqr++] = (int)queued_bytes;
    }
}

void tstat_qreorder_queue(uint64_t opp_us, uint64_t queue_us) {
    TS_NOW;
    if (ts.nqrq >= TSTAT) return;
    ts.qr_queue[ts.nqrq] = (int)queue_us;
    // Realised bound: saving can exceed neither the opportunity nor
    // the queue time actually waited.
    ts.qr_real[ts.nqrq++] = (int)(opp_us < queue_us ? opp_us : queue_us);
}

// Byte Cap shadow snapshots (run 68): a small ring keyed by
// picture seq, written at strip 0's put (read thread), joined
// at picture completion (read thread) and at strip 0's send /
// stale drop (send thread) - hence the mutex, where the plain
// counters above ride the existing racy-by-design pattern. A
// snapshot evicted incomplete (its picture never completed or
// never sent inside 64 pictures) is counted lost, never joined
// to the wrong picture: seq must match exactly.
#define BYTECAP_SNAP_RING 64
static struct {
    int seq;             // -1: empty
    int64_t eff_age_us;  // -1: invalid chip sample
    int chip_bytes;
    int depth;
    int scale[BYTECAP_CELLS];
    uint32_t pic_bytes;  // strips' packet bytes so far
    int complete;        // last strip put
    int sent;            // strip 0 queue joined
    int dropped;         // stale-drop joined
} bc_snap[BYTECAP_SNAP_RING];
static pthread_mutex_t bc_mtx = PTHREAD_MUTEX_INITIALIZER;
static int bc_snap_init;

static int bc_slot(int pic_seq) {
    return ((pic_seq % BYTECAP_SNAP_RING) + BYTECAP_SNAP_RING) % BYTECAP_SNAP_RING;
}

void tstat_bytecap_snap(int pic_seq, int64_t eff_age_us, int chip_bytes,
                        int depth) {
    TS_NOW;
    pthread_mutex_lock(&bc_mtx);
    if (!bc_snap_init) {
        for (int i = 0; i < BYTECAP_SNAP_RING; i++) bc_snap[i].seq = -1;
        bc_snap_init = 1;
    }
    const int i = bc_slot(pic_seq);
    if (bc_snap[i].seq >= 0 && bc_snap[i].seq != pic_seq &&
        !(bc_snap[i].complete && (bc_snap[i].sent || bc_snap[i].dropped)))
        ts.bc_lost++;
    bc_snap[i].seq = pic_seq;
    bc_snap[i].eff_age_us = eff_age_us;
    bc_snap[i].chip_bytes = chip_bytes;
    bc_snap[i].depth = depth;
    bc_snap[i].pic_bytes = 0;
    bc_snap[i].complete = bc_snap[i].sent = bc_snap[i].dropped = 0;
    ts.bc_pics++;
    if (eff_age_us < 0) {
        ts.bc_invalid++;   // unknown, never treated as empty
        for (int c = 0; c < BYTECAP_CELLS; c++) bc_snap[i].scale[c] = 1000;
    } else {
        if (ts.nbc_eff < TSTAT) ts.bc_eff[ts.nbc_eff++] = (int)eff_age_us;
        for (int c = 0; c < BYTECAP_CELLS; c++) {
            bc_snap[i].scale[c] = bytecap_scale_us(eff_age_us, c);
            if (bytecap_binds(bc_snap[i].scale[c])) ts.bc_bind[c]++;
        }
        if (bytecap_binds(bc_snap[i].scale[BYTECAP_HEADLINE]) &&
            ts.nbc_scale < TSTAT)
            ts.bc_scale[ts.nbc_scale++] = bc_snap[i].scale[BYTECAP_HEADLINE];
    }
    pthread_mutex_unlock(&bc_mtx);
}

void tstat_bytecap_put(int pic_seq, uint32_t total_bytes, int last_strip) {
    TS_NOW;
    pthread_mutex_lock(&bc_mtx);
    const int i = bc_slot(pic_seq);
    if (bc_snap_init && bc_snap[i].seq == pic_seq && !bc_snap[i].complete) {
        bc_snap[i].pic_bytes += total_bytes;
        if (last_strip) {
            bc_snap[i].complete = 1;
            if (bc_snap[i].eff_age_us >= 0 &&
                bytecap_binds(bc_snap[i].scale[BYTECAP_HEADLINE]) &&
                ts.nbc_bytes < TSTAT)
                ts.bc_bytes[ts.nbc_bytes++] = (int)bc_snap[i].pic_bytes;
        }
    }
    pthread_mutex_unlock(&bc_mtx);
}

void tstat_bytecap_queue(int pic_seq, uint64_t queue_us) {
    TS_NOW;
    pthread_mutex_lock(&bc_mtx);
    const int i = bc_slot(pic_seq);
    if (bc_snap_init && bc_snap[i].seq == pic_seq && !bc_snap[i].sent) {
        bc_snap[i].sent = 1;
        if (bc_snap[i].eff_age_us >= 0 &&
            bytecap_binds(bc_snap[i].scale[BYTECAP_HEADLINE]) &&
            ts.nbc_queue < TSTAT)
            ts.bc_queue[ts.nbc_queue++] = (int)queue_us;
    }
    pthread_mutex_unlock(&bc_mtx);
}

void tstat_bytecap_dropped(int pic_seq) {
    TS_NOW;
    pthread_mutex_lock(&bc_mtx);
    const int i = bc_slot(pic_seq);
    if (bc_snap_init && bc_snap[i].seq == pic_seq && !bc_snap[i].dropped) {
        bc_snap[i].dropped = 1;
        if (bc_snap[i].eff_age_us >= 0 &&
            bytecap_binds(bc_snap[i].scale[BYTECAP_HEADLINE]))
            ts.bc_stale_bound++;
    }
    pthread_mutex_unlock(&bc_mtx);
}

// Packet-length counters (run 68, always on, send thread):
// length percentiles per strip, the 10,213-byte cliff crossing
// rate and tail size, write time by write count - the grant
// penalty the gate prices. Sent packets only: a stale-dropped
// packet pays no write and is not counted.
void tstat_pktsize(int strip, int total_bytes, uint64_t write_us) {
    TS_NOW;
    if (strip < 0 || strip > 3 || total_bytes <= 0) return;
    if (ts.npkt[strip] < TSTAT) ts.pkt_len[strip][ts.npkt[strip]++] = total_bytes;
    if (pktsize_crosses(total_bytes)) {
        ts.pkt_over[strip]++;
        if (ts.npkt_tail < TSTAT)
            ts.pkt_tail[ts.npkt_tail++] = pktsize_tail_bytes(total_bytes);
        if (ts.npkt_w2 < TSTAT) ts.pkt_w2[ts.npkt_w2++] = (int)write_us;
    } else if (ts.npkt_w1 < TSTAT) {
        ts.pkt_w1[ts.npkt_w1++] = (int)write_us;
    }
}

void tstat_tdd(int strip, double phase_us, double period_us, double vlen_us,
               uint64_t queue_us, uint64_t write_us) {
    TS_NOW;
    if (strip < 0 || strip > 3) return;
    if (phase_us < 0 || period_us <= 0 || vlen_us <= 0) { ts.tdd_no_clock++; return; }
    // One frame shape per window: a period/vlen change
    // (width step, re-formed link) restarts the buckets
    // rather than mixing phases across grids.
    if ((ts.tdd_period_us && ts.tdd_period_us != period_us) ||
        (ts.tdd_vlen_us && ts.tdd_vlen_us != vlen_us)) {
        memset(ts.tdd_n, 0, sizeof(ts.tdd_n));
        memset(ts.tdd_qw, 0, sizeof(ts.tdd_qw));
        memset(ts.tdd_w, 0, sizeof(ts.tdd_w));
        memset(ts.tdd_win_n, 0, sizeof(ts.tdd_win_n));
        memset(ts.tdd_gap_n, 0, sizeof(ts.tdd_gap_n));
        memset(ts.tdd_win_qw, 0, sizeof(ts.tdd_win_qw));
        memset(ts.tdd_gap_qw, 0, sizeof(ts.tdd_gap_qw));
        memset(ts.tdd_hist, 0, sizeof(ts.tdd_hist));
    }
    ts.tdd_period_us = period_us;
    ts.tdd_vlen_us = vlen_us;
    const int b = tdd_bucket(phase_us, period_us);
    if (b < 0) { ts.tdd_no_clock++; return; }
    ts.tdd_n[strip][b]++;
    ts.tdd_qw[strip][b] += queue_us + write_us;
    ts.tdd_w[strip][b] += write_us;
    if (tdd_in_window(phase_us, vlen_us)) {
        ts.tdd_win_n[strip]++; ts.tdd_win_qw[strip] += queue_us + write_us;
    } else {
        ts.tdd_gap_n[strip]++; ts.tdd_gap_qw[strip] += queue_us + write_us;
    }
    if (strip == 0 || strip == 3) {
        const int h = tdd_hist16(phase_us, period_us);
        if (h >= 0) ts.tdd_hist[strip == 3][h]++;
    }
}

// The window handed over, and what goes with it that the video threads also
// write under a lock of theirs: taken by the send thread, so that no printing
// thread is ever caught holding one.
static pthread_mutex_t pr_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pr_cv = PTHREAD_COND_INITIALIZER;
static tstat_win *pr_win;                      // being printed, NULL: none
static uint64_t pr_end;
static int pr_running;
static bytecap_window bc_win;
static int pr_lat[1024], pr_nlat;
static bbc_write_counts pr_writes;
#define WINDOW_US 5000000
#define WRITES_FMT "pieces %u: %u refused, %u cut, %u unanswered; calls: %u short, %u failed"
#define WRITES(w) (w).pieces, (w).refused, (w).cut, (w).unanswered, (w).partial, (w).lost

// One window's 5 s lines, and the window empty again for its next turn.
static void tstat_print(tstat_win *w, uint64_t end) {
    image_isp_info isp;
    image_get_info(&isp);
    // The video stopped in the middle of it, or the printer was held up.
    if (end - ts.t0 >= WINDOW_US + WINDOW_US / 10)
        say("video: THE WINDOW BELOW IS %.1f s LONG, NOT 5\n", (end - ts.t0) / 1e6);
    // Run 47: one instantaneous sample at print time, not a window
    // statistic; cap/antiflicker name what bounded it (0 cap: the
    // tuning table's own, 10 ms before gain, 16.5 ms in the dark).
    // iso reads 0 where the backend does not report it (the P1) -
    // say so instead of printing a fake ISO 0.
    // chip-ask: when the radio's queue was asked for. After the write
    // (video/chipsample.h) the slice no longer waits for the answer, so the
    // queue times (KA_H_T_QUEUE with them) and the chip TX queue are not to be
    // compared with a build that has no such word here.
    if (isp.iso > 0)
        say("video: timing (5 s) pic seq %d..%d: exposure now %u us (cap %u us, antiflicker %d Hz), iso %.0f, chip-ask after-write\n",
               ts.seq_first, ts.seq_last,
               isp.exp_time_us, image_max_exposure_us, image_antiflicker_hz(), isp.iso * 100);
    else
        say("video: timing (5 s) pic seq %d..%d: exposure now %u us (cap %u us, antiflicker %d Hz), iso n/a, chip-ask after-write\n",
               ts.seq_first, ts.seq_last,
               isp.exp_time_us, image_max_exposure_us, image_antiflicker_hz());
    tstat_line("capture -> first slice out", ts.first, ts.nf);
    tstat_line("capture -> last slice out", ts.last, ts.nl);
    if (ts.ns[0] || ts.ns[1]) {
        char name[40];
        for (int k = 0; k < 4; k++) {
            if (!ts.ns[k]) continue;
            snprintf(name, sizeof(name), "capture -> strip %d out", k);
            tstat_line(name, ts.strip_out[k], ts.ns[k]);
        }
    }
    tstat_line("slice out -> send start", ts.queue, ts.nq);
    tstat_line(video_send_window() > 1 ? "send call (window wait)" : "send start -> radio ack", ts.write, ts.nq);
    // Per strip, the queue/write split (strip 0 gates the beam race;
    // the aggregate lines above mix the strips together).
    if (ts.nsq[0] || ts.nsq[1]) {
        char name[40];
        for (int k = 0; k < 4; k++) {
            if (!ts.nsq[k]) continue;
            snprintf(name, sizeof(name), "strip %d queue", k);
            tstat_line(name, ts.strip_queue[k], ts.nsq[k]);
            snprintf(name, sizeof(name), "strip %d write", k);
            tstat_line(name, ts.strip_write[k], ts.nsq[k]);
        }
    }
    // TDD phase buckets (run 64): queue+write by ready
    // phase, per strip, with the retune kill readout.
    // Bucket b covers phase [b*T/8, (b+1)*T/8) from
    // window-open; in-window is phase < vlen. Means, not
    // percentiles - the model predicts a mean excess.
    {
        unsigned tot = 0;
        for (int k = 0; k < 4; k++) tot += ts.tdd_win_n[k] + ts.tdd_gap_n[k];
        if (tot || ts.tdd_no_clock) {
            say("  tdd phase: period %.2f ms vlen %.2f ms n=%u no-clock %u"
                   " (bucket: n mean-qw/mean-write ms)\n",
                   ts.tdd_period_us / 1000.0, ts.tdd_vlen_us / 1000.0,
                   tot, ts.tdd_no_clock);
            for (int k = 0; k < 4; k++) {
                if (!ts.tdd_win_n[k] && !ts.tdd_gap_n[k]) continue;
                say("  tdd strip %d:", k);
                for (int b = 0; b < TDD_BUCKETS; b++)
                    say(" [%d] %u %.2f/%.2f", b, ts.tdd_n[k][b],
                           ts.tdd_n[k][b] ? (double)ts.tdd_qw[k][b] / ts.tdd_n[k][b] / 1000.0 : -1.0,
                           ts.tdd_n[k][b] ? (double)ts.tdd_w[k][b] / ts.tdd_n[k][b] / 1000.0 : -1.0);
                say(" | win n=%u mean-qw %.2f gap n=%u mean-qw %.2f ms\n",
                       ts.tdd_win_n[k],
                       ts.tdd_win_n[k] ? (double)ts.tdd_win_qw[k] / ts.tdd_win_n[k] / 1000.0 : -1.0,
                       ts.tdd_gap_n[k],
                       ts.tdd_gap_n[k] ? (double)ts.tdd_gap_qw[k] / ts.tdd_gap_n[k] / 1000.0 : -1.0);
            }
            for (int h = 0; h < 2; h++) {
                unsigned hn = 0;
                for (int b = 0; b < TDD_HIST16; b++) hn += ts.tdd_hist[h][b];
                if (!hn) continue;
                say("  tdd strip %d phase hist16:", h ? 3 : 0);
                for (int b = 0; b < TDD_HIST16; b++) say(" %u", ts.tdd_hist[h][b]);
                say("\n");
            }
            // Kill readout (section 6): strip 0 gap-win,
            // clustering, chip-age p50 vs one window.
            double gap_win = -1;
            if (ts.tdd_gap_n[0] && ts.tdd_win_n[0])
                gap_win = (double)ts.tdd_gap_qw[0] / ts.tdd_gap_n[0] -
                          (double)ts.tdd_win_qw[0] / ts.tdd_win_n[0];
            unsigned s0n = ts.tdd_win_n[0] + ts.tdd_gap_n[0], s0max = 0;
            for (int b = 0; b < TDD_BUCKETS; b++)
                if (ts.tdd_n[0][b] > s0max) s0max = ts.tdd_n[0][b];
            const double share = s0n ? (double)s0max / s0n : -1;
            double cage50 = -1;
            if (ts.nchip_age) {
                qsort(ts.chip_age, ts.nchip_age, sizeof(int), cmp_int);
                cage50 = tstat_pct_sorted(ts.chip_age, ts.nchip_age, 500);
            }
            const int kill = tdd_kill_mask(gap_win, (int)ts.tdd_gap_n[0],
                                           (int)ts.tdd_win_n[0], share, (int)s0n,
                                           cage50, ts.tdd_vlen_us);
            say("  tdd kill readout: strip0 gap-win %s%.2f ms (kill <0.30) "
                   "max-bucket share %.2f n=%u (kill >0.25 clustered) "
                   "chip-age p50 %.2f ms vs window %.2f (kill >window) -> %s%s%s%s\n",
                   gap_win < 0 && !(ts.tdd_gap_n[0] && ts.tdd_win_n[0]) ? "n/a " : "",
                   gap_win / 1000.0, share, s0n, cage50 / 1000.0,
                   ts.tdd_vlen_us / 1000.0,
                   kill ? "KILL" : "no kill this window",
                   kill & TDD_KILL_GAP ? " gap" : "",
                   kill & TDD_KILL_CLUSTER ? " cluster" : "",
                   kill & TDD_KILL_CHIP ? " chip" : "");
        }
        memset(ts.tdd_n, 0, sizeof(ts.tdd_n));
        memset(ts.tdd_qw, 0, sizeof(ts.tdd_qw));
        memset(ts.tdd_w, 0, sizeof(ts.tdd_w));
        memset(ts.tdd_win_n, 0, sizeof(ts.tdd_win_n));
        memset(ts.tdd_gap_n, 0, sizeof(ts.tdd_gap_n));
        memset(ts.tdd_win_qw, 0, sizeof(ts.tdd_win_qw));
        memset(ts.tdd_gap_qw, 0, sizeof(ts.tdd_gap_qw));
        memset(ts.tdd_hist, 0, sizeof(ts.tdd_hist));
        ts.tdd_no_clock = 0;
    }
    // The ring as the sender found it, and Ring Cap's counters. Always
    // printed: with the cap off this is the measurement that sizes it.
    {
        unsigned pauses = __atomic_exchange_n(&ringcap_pauses, 0, __ATOMIC_RELAXED);
        unsigned pause_ms = __atomic_exchange_n(&ringcap_pause_ms, 0, __ATOMIC_RELAXED);
        unsigned dropped = __atomic_exchange_n(&ringcap_dropped_capture, 0, __ATOMIC_RELAXED);
        unsigned stale_p = __atomic_exchange_n(&ringcap_stale_pics, 0, __ATOMIC_RELAXED);
        unsigned stale_s = __atomic_exchange_n(&ringcap_stale_slices, 0, __ATOMIC_RELAXED);
        unsigned trims = __atomic_exchange_n(&ringcap_venc_downs, 0, __ATOMIC_RELAXED);
        int chip_p50 = -1;
        int cap = video_ring_cap_ms();
        say("  ring depth hist 0:%u 1:%u 2:%u 3:%u 4-7:%u 8-15:%u 16+:%u\n",
               ts.depth_hist[0], ts.depth_hist[1], ts.depth_hist[2], ts.depth_hist[3],
               ts.depth_hist[4], ts.depth_hist[5], ts.depth_hist[6]);
        tstat_line("ring head age", ts.head_age, ts.nha);
        // Depth and chip percentiles (run 41): the histogram
        // buckets hide the tail the Ring Cap allowance is sized
        // from; p50/p95/p99/max name it. Log-only.
        if (ts.ndepth) {
            qsort(ts.depth, ts.ndepth, sizeof(int), cmp_int);
            say("  %-26s n=%4d p50 %6d  p95 %6d  p99 %6d  max %6d slices\n",
                   "ring depth", ts.ndepth,
                   tstat_pct_sorted(ts.depth, ts.ndepth, 500),
                   tstat_pct_sorted(ts.depth, ts.ndepth, 950),
                   tstat_pct_sorted(ts.depth, ts.ndepth, 990),
                   ts.depth[ts.ndepth - 1]);
        }
        if (ts.nchip) {
            qsort(ts.chip, ts.nchip, sizeof(int), cmp_int);
            chip_p50 = tstat_pct_sorted(ts.chip, ts.nchip, 500);
            say("  %-26s n=%4d p50 %6d  p90 %6d  p95 %6d  p99 %6d  max %6d bytes\n",
                   "chip TX queue", ts.nchip,
                   tstat_pct_sorted(ts.chip, ts.nchip, 500),
                   tstat_pct_sorted(ts.chip, ts.nchip, 900),
                   tstat_pct_sorted(ts.chip, ts.nchip, 950),
                   tstat_pct_sorted(ts.chip, ts.nchip, 990),
                   ts.chip[ts.nchip - 1]);
        }
        if (cap > 0)
            say("  ring cap %d ms: %u pauses (%u ms), %u dropped at capture, "
                   "%u stale pictures (%u slices) dropped, %u trims\n",
                   cap, pauses, pause_ms, dropped, stale_p, stale_s, trims);
        else
            say("  ring cap off\n");
        // Ring verdict (run 44): the fields that decide the
        // chip allowance and the cap default from a flight
        // log - eff-age percentiles, shadow would-trip
        // slices at 8/4 ms (cap off: what it would have
        // done; cap on: residual over-cap slices), chip
        // p50 in pictures against the one-picture
        // allowance, and the bitrate-share context the
        // queue formed under. Log-only.
        {
            const int tgt = radio_tgt_bitrate();
            const int vf = video_tgt_fps();
            const int allow = ringcap_allowance_bytes(tgt, vf);
            double eff50 = -1, eff95 = -1, eff99 = -1, effmax = -1;
            if (ts.neff) {
                qsort(ts.eff_age, ts.neff, sizeof(int), cmp_int);
                eff50 = tstat_pct_sorted(ts.eff_age, ts.neff, 500) / 1000.0;
                eff95 = tstat_pct_sorted(ts.eff_age, ts.neff, 950) / 1000.0;
                eff99 = tstat_pct_sorted(ts.eff_age, ts.neff, 990) / 1000.0;
                effmax = ts.eff_age[ts.neff - 1] / 1000.0;
            }
            double cage95 = -1;
            if (ts.nchip_age) {
                qsort(ts.chip_age, ts.nchip_age, sizeof(int), cmp_int);
                cage95 = tstat_pct_sorted(ts.chip_age, ts.nchip_age, 950) / 1000.0;
            }
            say("  ring verdict: eff-age n=%d p50 %.2f p95 %.2f p99 %.2f max %.2f ms, "
                   "chip-age p95 %.2f ms, would-trip8 %u would-trip4 %u slices, "
                   "allowance %d B/pic chip-p50 %.2f pic, share %d permille "
                   "tgt %d kbps thr %d mcs %d\n",
                   ts.neff, eff50, eff95, eff99, effmax, cage95,
                   ts.would8, ts.would4, allow,
                   allow > 0 && chip_p50 >= 0
                       ? (double)chip_p50 / allow : -1.0,
                   radio_bitrate_share(), tgt,
                   radio_throughput(), radio_mcs());
        }
        if (video_link_fallback_rung() >= 0)
            say("  link-fallback R%d trim %d permille\n",
                   video_link_fallback_rung(), video_link_fallback_trim());
        // Queue Reorder shadow (run 66): printed only where a
        // snapshot was taken this window (SHADOW; OFF takes none
        // and prints nothing - today exactly). Shape/geom/cap/
        // tgt/mcs context is mandatory: the opportunity rate is
        // not comparable across those cells without it. Gate
        // (pre-registered): proceed only if >=3% of pictures
        // opp>=1ms chip-ok or p99 opp>=2ms chip-ok over >=2
        // range flights + one clean; kill if <1% reach
        // opp>=0.5ms chip-ok at range.
        if (ts.qr_pics) {
            double o50 = -1, o95 = -1, o99 = -1, omax = -1, qb95 = -1;
            if (ts.nqr) {
                qsort(ts.qr_opp, ts.nqr, sizeof(int), cmp_int);
                qsort(ts.qr_queued, ts.nqr, sizeof(int), cmp_int);
                o50 = tstat_pct_sorted(ts.qr_opp, ts.nqr, 500) / 1000.0;
                o95 = tstat_pct_sorted(ts.qr_opp, ts.nqr, 950) / 1000.0;
                o99 = tstat_pct_sorted(ts.qr_opp, ts.nqr, 990) / 1000.0;
                omax = ts.qr_opp[ts.nqr - 1] / 1000.0;
                qb95 = tstat_pct_sorted(ts.qr_queued, ts.nqr, 950);
            }
            double q95 = -1, r95 = -1;
            if (ts.nqrq) {
                qsort(ts.qr_queue, ts.nqrq, sizeof(int), cmp_int);
                qsort(ts.qr_real, ts.nqrq, sizeof(int), cmp_int);
                q95 = tstat_pct_sorted(ts.qr_queue, ts.nqrq, 950) / 1000.0;
                r95 = tstat_pct_sorted(ts.qr_real, ts.nqrq, 950) / 1000.0;
            }
            say("  qreorder shadow: pics %u opp>=0.25/0.5/1/2/4ms %u/%u/%u/%u/%u "
                   "opp p50 %.2f p95 %.2f p99 %.2f max %.2f ms, prev-bottom queued B p95 %.0f "
                   "inflight-only %u, chip-over pics %u opp>=1ms&chip-ok %u, strip1 opp>=1ms %u, "
                   "trunc %u, strip0 queue p95 %.2f realised-bound p95 %.2f ms (n=%d), "
                   "cap %d tgt %d kbps mcs %d predict %d\n",
                   ts.qr_pics, ts.qr_ge[0], ts.qr_ge[1], ts.qr_ge[2], ts.qr_ge[3], ts.qr_ge[4],
                   o50, o95, o99, omax, qb95, ts.qr_inflight_only, ts.qr_chip_over,
                   ts.qr_ge1_chipok, ts.qr_strip1_ge1, ts.qr_trunc, q95, r95, ts.nqrq,
                   cap,
                   radio_tgt_bitrate(), radio_mcs(), video_predict());
            ts.nqr = ts.nqrq = 0;
            ts.qr_pics = ts.qr_inflight_only = ts.qr_chip_over = 0;
            ts.qr_ge1_chipok = ts.qr_strip1_ge1 = ts.qr_trunc = 0;
            memset(ts.qr_ge, 0, sizeof(ts.qr_ge));
        }
        // Byte Cap shadow (run 68): printed only where a
        // snapshot was taken this window (SHADOW; OFF takes
        // none and prints nothing - today exactly). Bound
        // figures are the headline cell (knee 4 ms, floor
        // 700); the grid line is would-bind counts in cell
        // order knee {2,4,6} x floor {500,700}. Shape/geom/
        // cap/link-fallback/tgt/mcs/qreorder/predict context is
        // mandatory, as on the qreorder line. Gate
        // (pre-registered): proceed only if would-bind >=3%
        // of pictures at some grid point with bound strip-0
        // queue p95 >=2 ms chip-ok, the bench RC step test
        // lands >=50% in the next picture, and binds are not
        // mostly stale-dropped/Link-Fallback-trimmed; kill if eff-age
        // p99 <4 ms at range or bound queue p95 <1 ms.
        if (ts.bc_pics) {
            double e50 = -1, e95 = -1, e99 = -1;
            if (ts.nbc_eff) {
                qsort(ts.bc_eff, ts.nbc_eff, sizeof(int), cmp_int);
                e50 = tstat_pct_sorted(ts.bc_eff, ts.nbc_eff, 500) / 1000.0;
                e95 = tstat_pct_sorted(ts.bc_eff, ts.nbc_eff, 950) / 1000.0;
                e99 = tstat_pct_sorted(ts.bc_eff, ts.nbc_eff, 990) / 1000.0;
            }
            double b50 = -1, q95 = -1;
            int s5 = -1;
            if (ts.nbc_bytes) {
                qsort(ts.bc_bytes, ts.nbc_bytes, sizeof(int), cmp_int);
                b50 = tstat_pct_sorted(ts.bc_bytes, ts.nbc_bytes, 500) / 1024.0;
            }
            if (ts.nbc_queue) {
                qsort(ts.bc_queue, ts.nbc_queue, sizeof(int), cmp_int);
                q95 = tstat_pct_sorted(ts.bc_queue, ts.nbc_queue, 950) / 1000.0;
            }
            if (ts.nbc_scale) {
                qsort(ts.bc_scale, ts.nbc_scale, sizeof(int), cmp_int);
                s5 = tstat_pct_sorted(ts.bc_scale, ts.nbc_scale, 50);
            }
            unsigned bc_spills = 0, bc_pics_total = 0;
            video_byte_cap_counts(&bc_spills, &bc_pics_total);
            say("  bytecap: spills %u/%u scale %d, shadow-grid:  pics %u eff-age p50 %.2f p95 %.2f p99 %.2f ms invalid-chip %u, "
                   "would-bind knee2/4/6xfloor500/700 %u/%u/%u/%u/%u/%u, "
                   "headline knee4/floor700 scale p5 %d bound-pic bytes p50 %.1f KB queue p95 %.2f ms (n=%d/%d), "
                   "stale-dropped-bound %u lost %u, cap %d link-fallback R%d tgt %d kbps mcs %d qreorder %d predict %d\n",
                   bc_spills, bc_pics_total, video_byte_cap_scale(),
                   ts.bc_pics, e50, e95, e99, ts.bc_invalid,
                   ts.bc_bind[0], ts.bc_bind[1], ts.bc_bind[2],
                   ts.bc_bind[3], ts.bc_bind[4], ts.bc_bind[5],
                   s5, b50, q95, ts.nbc_bytes, ts.nbc_queue,
                   ts.bc_stale_bound, ts.bc_lost,
                   cap,
                   video_link_fallback_rung(), radio_tgt_bitrate(), radio_mcs(),
                   video_queue_reorder(), video_predict());
            ts.nbc_eff = ts.nbc_bytes = ts.nbc_queue = ts.nbc_scale = 0;
            ts.bc_pics = ts.bc_invalid = ts.bc_stale_bound = ts.bc_lost = 0;
            memset(ts.bc_bind, 0, sizeof(ts.bc_bind));
        }
        // Byte Cap effectiveness (bytecap5s, always on):
        // one parseable key=value line per 5 s window in
        // every mode - OFF is the A/B baseline (scale 1000,
        // no binds/floor hits, spills would-spill), SOFT/
        // HARD judge from cap/avg/tgt means, pic bytes,
        // spills, floor hits and binds alone. Window
        // aggregates reset here (and on a profile change);
        // scale_now/enc_cmd/ring/chip are at print time,
        // ring/chip p95 over the window's samples (-1: none;
        // depth/chip arrays were sorted above).
        {
            char bc_line[512];
            bytecap_format_5s(bc_line, sizeof(bc_line),
                              video_byte_cap(),
                              (int)((end - ts.t0) / 1000),
                              video_tgt_fps(), &bc_win,
                              video_byte_cap_scale(), video_kbps(),
                              ts.ndepth ? tstat_pct_sorted(ts.depth, ts.ndepth, 950) : -1,
                              ts.ndepth ? ts.depth[ts.ndepth - 1] : -1,
                              ts.nchip ? tstat_pct_sorted(ts.chip, ts.nchip, 950) : -1);
            say("  %s\n", bc_line);
        }
        // Packet-length counters (run 68, always on): the
        // 10,213-byte write cliff. Lengths are whole KA
        // packets (62 B overhead included, 70 on an echo first slice). Gate: kill the
        // packet-cap branch if crossing <2% of strip packets
        // or the 2-write write-time p95 exceeds 1-write by
        // <0.3 ms; proceed to a byte-budget discussion only
        // at >=5% crossing on a strip with >=0.5 ms penalty.
        if (ts.npkt[0] || ts.npkt[1] || ts.npkt[2] || ts.npkt[3]) {
            double p50[4], p95[4];
            int mx = 0;
            unsigned tot = 0, over = 0;
            for (int k = 0; k < 4; k++) {
                p50[k] = p95[k] = -1;
                tot += (unsigned)ts.npkt[k];
                over += ts.pkt_over[k];
                if (!ts.npkt[k]) continue;
                qsort(ts.pkt_len[k], ts.npkt[k], sizeof(int), cmp_int);
                p50[k] = tstat_pct_sorted(ts.pkt_len[k], ts.npkt[k], 500) / 1024.0;
                p95[k] = tstat_pct_sorted(ts.pkt_len[k], ts.npkt[k], 950) / 1024.0;
                if (ts.pkt_len[k][ts.npkt[k] - 1] > mx)
                    mx = ts.pkt_len[k][ts.npkt[k] - 1];
            }
            int tail50 = -1, tail95 = -1;
            if (ts.npkt_tail) {
                qsort(ts.pkt_tail, ts.npkt_tail, sizeof(int), cmp_int);
                tail50 = tstat_pct_sorted(ts.pkt_tail, ts.npkt_tail, 500);
                tail95 = tstat_pct_sorted(ts.pkt_tail, ts.npkt_tail, 950);
            }
            double w1_50 = -1, w1_95 = -1, w2_50 = -1, w2_95 = -1;
            if (ts.npkt_w1) {
                qsort(ts.pkt_w1, ts.npkt_w1, sizeof(int), cmp_int);
                w1_50 = tstat_pct_sorted(ts.pkt_w1, ts.npkt_w1, 500) / 1000.0;
                w1_95 = tstat_pct_sorted(ts.pkt_w1, ts.npkt_w1, 950) / 1000.0;
            }
            if (ts.npkt_w2) {
                qsort(ts.pkt_w2, ts.npkt_w2, sizeof(int), cmp_int);
                w2_50 = tstat_pct_sorted(ts.pkt_w2, ts.npkt_w2, 500) / 1000.0;
                w2_95 = tstat_pct_sorted(ts.pkt_w2, ts.npkt_w2, 950) / 1000.0;
            }
            say("  pkt size: strip len KB p50 %.1f/%.1f/%.1f/%.1f p95 %.1f/%.1f/%.1f/%.1f max %.1f, "
                   "over-write-max %u/%u/%u/%u of %u, tail B p50 %d p95 %d, "
                   "write ms 1-write p50 %.2f p95 %.2f (n=%d) 2-write p50 %.2f p95 %.2f (n=%d), "
                   "batch %s, " WRITES_FMT "\n",
                   p50[0], p50[1], p50[2], p50[3],
                   p95[0], p95[1], p95[2], p95[3], mx / 1024.0,
                   ts.pkt_over[0], ts.pkt_over[1], ts.pkt_over[2], ts.pkt_over[3],
                   tot, tail50, tail95, w1_50, w1_95, ts.npkt_w1,
                   w2_50, w2_95, ts.npkt_w2, bbc_write_batch() ? "on" : "off",
                   WRITES(pr_writes));
            ts.npkt[0] = ts.npkt[1] = ts.npkt[2] = ts.npkt[3] = 0;
            ts.pkt_over[0] = ts.pkt_over[1] = ts.pkt_over[2] = ts.pkt_over[3] = 0;
            ts.npkt_tail = ts.npkt_w1 = ts.npkt_w2 = 0;
        } else if (pr_writes.pieces || pr_writes.partial || pr_writes.lost) {
            // Whole pictures, no strips (or none that went): what the radio did
            // with the writes is said all the same.
            say("  pkt size: no strips, batch %s, " WRITES_FMT "\n", bbc_write_batch() ? "on" : "off", WRITES(pr_writes));
        }
        ts.nha = ts.nchip = ts.ndepth = 0;
        ts.neff = ts.nchip_age = 0;
        ts.would8 = ts.would4 = 0;
        memset(ts.depth_hist, 0, sizeof(ts.depth_hist));
        ts.nsq[0] = ts.nsq[1] = ts.nsq[2] = ts.nsq[3] = 0;
    }
    if (ts.nph) {
        char name[64];
        snprintf(name, sizeof(name), "last strip out, phase in TDD frame (period %.2f ms)",
                 ts.phase_period_us / 1000.0);
        tstat_line(name, ts.phase, ts.nph);
        ts.nph = 0;
    }
    if (video_send_window() > 1 && (pr_nlat || pr_writes.partial || pr_writes.lost)) {
        tstat_line("write -> radio ack", pr_lat, pr_nlat);
        if (pr_writes.partial || pr_writes.lost)
            say("  %u partial acknowledgements, %u writes never acknowledged\n", pr_writes.partial, pr_writes.lost);
    }
    if (imu_dev) {
        static uint64_t last_samples, last_sei_bytes;
        uint64_t n, sn, sb;
        uint32_t ov, lost;
        double per;
        imu_stats(&n, &ov, &lost, &per, &sn, &sb);
        say("  imu: %llu samples in 5 s, period %.1f us, %u FIFO overflows, %u packets lost, SEI %llu B/s\n",
               (unsigned long long)(n - last_samples), per, ov, lost, (unsigned long long)(sb - last_sei_bytes) / 5);
        last_samples = n;
        last_sei_bytes = sb;
    }
    ts.nf = ts.nl = ts.nq = 0; ts.ns[0] = ts.ns[1] = ts.ns[2] = ts.ns[3] = 0;
    ts.seq_first = ts.seq_last = -1;
    ts.t0 = 0;
    text_out();
}

// Nobody is in the window any more. Said where it takes a second, and again
// every five (a video thread stuck in the middle of a figure, or one that left
// it without a word): what it holds is not printed while somebody may write it,
// and no other window is until it is.
static int win_free(tstat_win *w) {
    static uint64_t since, said;
    const int in = __atomic_load_n(&w->users, __ATOMIC_SEQ_CST);
    const uint64_t now = mono_us();
    if (!in) {
        if (said) printf("video: the timing window is free after %.1f s, its lines follow\n", (now - since) / 1e6);
        since = said = 0;
        return 1;
    }
    if (!since) since = now;
    if (now - (said ? said : since) >= (said ? 5000000u : 1000000u)) {
        said = now;
        printf("video: NO TIMING LINES: %d thread%s still in the window handed over %.1f s ago\n",
               in, in > 1 ? "s" : "", (now - since) / 1e6);
    }
    return 0;
}

static void *print_thread(void *arg) {
    (void)arg;
    // Never real-time, whoever started it.
    struct sched_param sp = { 0 };
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    for (;;) {
        pthread_mutex_lock(&pr_mtx);
        while (!pr_win) pthread_cond_wait(&pr_cv, &pr_mtx);
        tstat_win *w = pr_win;
        const uint64_t end = pr_end;
        pthread_mutex_unlock(&pr_mtx);
        while (!win_free(w)) usleep(1000);
        tstat_print(w, end);
        pthread_mutex_lock(&pr_mtx);
        pr_win = NULL;
        pthread_mutex_unlock(&pr_mtx);
    }
    return NULL;
}

void tstat_start(void) {
    pthread_t t;
    if (pr_running) return;
    if (pthread_create(&t, NULL, print_thread, NULL)) {
        puts("video: no thread for the 5 s timing lines - the send thread prints them");
        return;
    }
    pthread_detach(t);
    pr_running = 1;
}

// The window is 5 s old: the other one from here, this one to the printer. Never
// waits: with the printer still on the last one it is tried again at the next
// slice, and the longer window's block says so.
static void tstat_hand_over(tstat_win *w, uint64_t end) {
    if (pthread_mutex_trylock(&pr_mtx)) return;
    if (!pr_win) {
        tstat_win *next = w == &win[0] ? &win[1] : &win[0];
        next->t0 = end;
        next->phase_period_us = ts.phase_period_us;   // the frame's shape goes on
        next->tdd_period_us = ts.tdd_period_us;
        next->tdd_vlen_us = ts.tdd_vlen_us;
        video_byte_cap_window_take(&bc_win);
        pr_nlat = bbc_take_latencies(&radio_video, pr_lat, 1024, &pr_writes);
        __atomic_store_n(&cur, next, __ATOMIC_RELEASE);
        pr_win = w;
        pr_end = end;
        if (pr_running) pthread_cond_signal(&pr_cv);
    }
    pthread_mutex_unlock(&pr_mtx);
}

void tstat_add(uint64_t pts, uint64_t got, uint64_t start, uint64_t end, int last_slice, int strip,
               int pic_seq) {
    // No thread to print: this one does, at the first slice that finds nobody
    // left in the window handed over - the same rule, and no waiting.
    if (!pr_running && pr_win && win_free(pr_win)) {
        tstat_print(pr_win, pr_end);
        pr_win = NULL;
    }
    TS_NOW;
    if (pic_seq >= 0) {
        if (ts.seq_first < 0) ts.seq_first = pic_seq;
        ts.seq_last = pic_seq;
    }
    int a = (int)(got - pts);
    if (last_slice) { if (ts.nl < TSTAT) ts.last[ts.nl++] = a; }
    else if (ts.nf < TSTAT) ts.first[ts.nf++] = a;
    if (strip >= 0 && strip <= 3 && ts.ns[strip] < TSTAT)
        ts.strip_out[strip][ts.ns[strip]++] = a;
    if (strip >= 0 && strip <= 3 && ts.nsq[strip] < TSTAT) {
        ts.strip_queue[strip][ts.nsq[strip]] = (int)(start - got);
        ts.strip_write[strip][ts.nsq[strip]++] = (int)(end - start);
    }
    if (ts.nq < TSTAT) { ts.queue[ts.nq] = (int)(start - got); ts.write[ts.nq++] = (int)(end - start); }
    if (!ts.t0) ts.t0 = end;
    if (end - ts.t0 >= WINDOW_US) tstat_hand_over(w, end);
}
