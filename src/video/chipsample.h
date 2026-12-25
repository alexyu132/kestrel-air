// When the send thread asks the radio how much of the video it still has
// queued (radio_ringbuf_left), and what the answer means. Pure logic the host
// tests can drive; video.c owns the thread.
//
// The question is a request and its reply over the radio's bus, 0.2-0.5 ms
// and longer while the radio is busy (radio/frame_edge.h), and the send thread
// waits for it. It used to be asked with a slice already in hand, so that
// slice - and every slice behind it - went out a round trip late: with Ring
// Cap on (Link Fallback forces it on) the 4 ms cadence is about every other
// strip at 60 fps.
// Now the slice goes first and the question comes after it, when the thread
// would otherwise be waiting for the encoder.
#pragma once
#include <stdint.h>

#define CHIPSAMPLE_EVERY_US 4000    // with Ring Cap on: at most this often
#define CHIPSAMPLE_STALE_US 16000   // ...and with slices waiting, not until this
                                    // old: Ring Cap takes a sample for 50 ms

// Ask now, a slice just sent? waiting: slices already queued behind it. They
// go first, unless the last answer is getting old - a ring that stays backed
// up is when Ring Cap needs the figure.
static inline int chipsample_due(int cap_ms, int waiting, uint64_t since_us) {
    if (cap_ms <= 0 || since_us < CHIPSAMPLE_EVERY_US) return 0;
    return waiting <= 0 || since_us >= CHIPSAMPLE_STALE_US;
}

// The backlog check that trims the rate: once in 50 ms, as stock, and the same
// rule - a slice waiting goes first, but not for long, since a ring that stays
// backed up is when the rate wants trimming.
static inline int backlog_due(int waiting, uint32_t since_ms) {
    if (since_ms < 50) return 0;
    return waiting <= 0 || since_ms >= 50 + CHIPSAMPLE_STALE_US / 1000;
}

// The answer as Ring Cap and the backlog check have always read it: the bytes
// queued ahead of the slice, not counting it. Asked after the write it counts
// the slice too, so that comes off again: the bytes of it the radio queued, all
// of them or, where the write failed on the way, the part before that. What the
// radio sent meanwhile is gone from both, so this can only read a little under
// the old figure, by what one round trip drains. -1 (no answer) stays -1.
static inline int chipsample_ahead(int left, int sent_bytes) {
    if (left < 0) return -1;
    if (sent_bytes <= 0) return left;
    return left > sent_bytes ? left - sent_bytes : 0;
}
