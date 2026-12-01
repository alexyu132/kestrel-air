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
