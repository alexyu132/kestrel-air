// --bb-verbose timing of the video path (see stats.c).
#pragma once
#include <stdint.h>

// The thread that prints the 5 s lines, at normal priority: the video threads
// only record. Without it the send thread prints them.
void tstat_start(void);
// One slice: captured at pts, out of the encoder at got, sent from start to
// end (all us, CLOCK_MONOTONIC).
// strip: the slice's KA_SLICE_STRIP index (0..3), or -1 where the caller
// does not know it (whole pictures).
void tstat_add(uint64_t pts, uint64_t got, uint64_t start, uint64_t end, int last_slice, int strip,
               int pic_seq);
// TDD phase buckets (run 64, log-only, always on like the
// rest of stats.c): one strip slice ready at phase_us
// relative to window-open (video/tdd_phase.h), with its
// queue (send start - encoder out) and write (ack - send
// start). queue+write is host pickup + write ack - the TDD
// wait sits inside it, conflated with airtime/resends;
// that conflation is what the kill readout judges.
void tstat_tdd(int strip, double phase_us, double period_us, double vlen_us,
               uint64_t queue_us, uint64_t write_us);
// Last slice of a picture, on the radio clock: its phase in the TDD
// frame (us on the radio clock, modulo the frame period). Log-only.
void tstat_phase(uint64_t ap_us, double frame_period_us);
// One slice the sender picked up: the ring depth behind it, its head age
// (now - t_got), and the chip TX queue's bytes (-1: no fresh sample).
// Log-only: the depth histogram and head-age/chip percentiles of the 5 s
// lines, sampled whether Ring Cap is on or off, so a flight with it off
// still sizes the queue it would bound. eff_age_us/chip_age_us are the
// verdict terms (run 44: head + chip age-equivalent, -1 where no fresh
// chip sample exists) for the eff-age percentiles and shadow would-trip
// counts at 8/4 ms.
void tstat_ring_sample(int depth, uint64_t head_age_us, int chip_bytes,
                       int64_t eff_age_us, int64_t chip_age_us);
// Queue Reorder shadow (run 66, SHADOW only - never called OFF): one
// strip-0 (strip 1: the profile-3 question, counted apart) snapshot at
// ring_put: the opportunity bound opp_us, the prev-bottom queued /
// in-flight bytes behind it, the chip sample at put (-1: none fresh)
// and whether it was chip-ok, and a truncated walk. And, from the
// send thread, that strip 0's measured queue time beside its bound:
// realised saving can exceed neither, so both distributions print.
void tstat_qreorder_snap(int strip, uint64_t opp_us, uint32_t queued_bytes,
                         uint32_t inflight_bytes, int chip_bytes, int chip_ok,
                         int trunc);
void tstat_qreorder_queue(uint64_t opp_us, uint64_t queue_us);
// Byte Cap shadow (run 68, SHADOW only - never called OFF): one
// strip-0 snapshot at ring-put (eff-age us, -1 where no fresh
// chip sample made it real; chip bytes, -1 likewise; ring
// depth), every strip's packet bytes carried to the picture
// total (last: the picture completed at put), and from the send
// thread strip 0's measured queue time and Ring Cap's stale
// drop, joined by picture seq in a small snapshot ring. The
// would-be scale grid is video/bytecap.h; no scale is applied.
void tstat_bytecap_snap(int pic_seq, int64_t eff_age_us, int chip_bytes,
                        int depth);
void tstat_bytecap_put(int pic_seq, uint32_t total_bytes, int last_strip);
void tstat_bytecap_queue(int pic_seq, uint64_t queue_us);
void tstat_bytecap_dropped(int pic_seq);
// Packet-length counters (run 68, always on): one sent strip
// packet's total bytes (overhead included) and its write time,
// for the 10,213-byte write-cliff line (video/pktsize.h).
void tstat_pktsize(int strip, int total_bytes, uint64_t write_us);

// Ring Cap's counters since the last 5 s line (video.c owns them, the
// timing print reads and resets them): pauses and their total length,
// pictures dropped at capture while paused, and the backstop's stale
// pictures and slices.
extern volatile unsigned ringcap_pauses, ringcap_pause_ms;
extern volatile unsigned ringcap_stale_pics, ringcap_stale_slices;
extern volatile unsigned ringcap_dropped_capture;
extern volatile unsigned ringcap_venc_downs;   // cap-trip bitrate trims (run 44)

// A percentile of a sorted sample array (run 41, chip/ring logging):
// q_permille 0..1000, index q*(n-1)/1000 - the same index the screen
// lock's slack percentiles use. -1 on no samples. Pure, host-tested.
static inline int tstat_pct_sorted(const int *sorted, int n, int q_permille) {
    if (!sorted || n <= 0) return -1;
    if (q_permille < 0) q_permille = 0;
    if (q_permille > 1000) q_permille = 1000;
    return sorted[(int)((long)q_permille * (n - 1) / 1000)];
}
