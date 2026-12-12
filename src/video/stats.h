// --bb-verbose timing of the video path (see stats.c).
#pragma once
#include <stdint.h>

// One slice: captured at pts, out of the encoder at got, sent from start to
// end (all us, CLOCK_MONOTONIC).
// strip: the slice's KA_SLICE_STRIP index (0..3), or -1 where the caller
// does not know it (whole pictures).
void tstat_add(uint64_t pts, uint64_t got, uint64_t start, uint64_t end, int last_slice, int strip);
// Last slice of a picture, on the radio clock: its phase in the TDD
// frame (us on the radio clock, modulo the frame period). Log-only.
void tstat_phase(uint64_t ap_us, double frame_period_us);
// One slice the sender picked up: the ring depth behind it, its head age
// (now - t_got), and the chip TX queue's bytes (-1: no fresh sample).
// Log-only: the depth histogram and head-age/chip percentiles of the 5 s
// lines, sampled whether Ring Cap is on or off, so a flight with it off
// still sizes the queue it would bound.
void tstat_ring_sample(int depth, uint64_t head_age_us, int chip_bytes);

// Ring Cap's counters since the last 5 s line (video.c owns them, the
// timing print reads and resets them): pauses and their total length,
// pictures dropped at capture while paused, and the backstop's stale
// pictures and slices.
extern volatile unsigned ringcap_pauses, ringcap_pause_ms;
extern volatile unsigned ringcap_stale_pics, ringcap_stale_slices;
extern volatile unsigned ringcap_dropped_capture;

// A percentile of a sorted sample array (run 41, chip/ring logging):
// q_permille 0..1000, index q*(n-1)/1000 - the same index the screen
// lock's slack percentiles use. -1 on no samples. Pure, host-tested.
static inline int tstat_pct_sorted(const int *sorted, int n, int q_permille) {
    if (!sorted || n <= 0) return -1;
    if (q_permille < 0) q_permille = 0;
    if (q_permille > 1000) q_permille = 1000;
    return sorted[(int)((long)q_permille * (n - 1) / 1000)];
}
