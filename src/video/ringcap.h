// Ring Cap (VIDEO > Ring Cap, KA_CMD_RING_CAP): the age bound on the air
// unit's packet ring, as pure logic the host tests can drive. video.c owns
// the threads and the counters; this decides.
//
// Today the ring is bounded by depth only (cache_monitor: bitrate down at
// depth >= 10, encoder input paused at >= 16, about four pictures), so a
// backed-up ring can hold some 67 ms of video. With a cap of 8 or 4 ms the
// read thread pauses the encoder's input as soon as the oldest queued
// slice (its t_got, when the encoder handed it out) is older than the cap,
// and resumes once the ring is down to one slice and the effective age is
// at most half the cap. Pausing input drops pictures before encode, so the
// P-chain stays continuous and the ground just repeats; nothing encoded is
// dropped by the pause. The send thread's backstop (ringcap_stale) is the
// one place encoded slices go: a head older than 25 ms has missed its
// picture's moment, so the whole picture goes by sequence number rather
// than one strip of it (a missing strip breaks that strip's references
// until the intra-refresh sweep cleans, and the joiner gives the picture
// up anyway; whole-picture is the same damage with less airtime spent).
//
// The chip's own TX queue counts as age too, so the backlog cannot just
// move from the ring into the radio: bytes past one picture at the target
// bitrate, at that bitrate. One picture is allowed because the chip
// normally holds about that much in flight to the TDD slots; counting it
// would trip an 8 ms cap on a healthy link (a picture at the target rate
// is 16.7 ms of bytes at 60 fps). The 5 s line logs the chip queue's
// percentiles so that allowance can be checked against a real flight.
#pragma once
#include <stdint.h>

#define RINGCAP_STALE_US 25000   // the send thread's whole-picture backstop
#define RINGCAP_VENC_DOWN_US 100000   // at most one bitrate trim per 100 ms

enum { RINGCAP_PAUSE = 1, RINGCAP_RESUME = 2, RINGCAP_VENC_DOWN = 4 };

typedef struct {
    int paused;
    uint64_t pause_since_us;
    uint64_t last_venc_down_us;
} ringcap_state;

// The chip queue's age-equivalent, us: the bytes past one picture at the
// target bitrate, drained at that bitrate. 0 where either figure is
// unknown (no sample yet, no target): unknown must not pause the encoder.
static inline uint64_t ringcap_chip_age_us(int chip_bytes, int tgt_kbps, int fps) {
    if (chip_bytes <= 0 || tgt_kbps <= 0 || fps <= 0) return 0;
    int64_t excess = (int64_t)chip_bytes - (int64_t)tgt_kbps * 1000 / (8 * fps);
    if (excess <= 0) return 0;
    return (uint64_t)(excess * 8000 / tgt_kbps);   // bytes*8 bits / kbps = ms
}

// Verdict helpers (run 44, log-only): the one-picture chip
// allowance in bytes at the target bitrate, and the effective
// age the cap judges (head age + chip age-equivalent). The 5 s
// verdict line prints allowance beside chip p50 in pictures -
// if chip p50 is far under one picture the allowance is hiding
// real age and should halve; eff-age percentiles and the
// shadow would-trip counts (cap off) say what an 8/4 ms cap
// would have done on that flight before anyone enables it.
static inline int ringcap_allowance_bytes(int tgt_kbps, int fps) {
    if (tgt_kbps <= 0 || fps <= 0) return 0;
    return (int)((int64_t)tgt_kbps * 1000 / (8 * fps));
}
static inline uint64_t ringcap_eff_age_us(int64_t head_age_us,
                                          uint64_t chip_age_us) {
    return (head_age_us > 0 ? (uint64_t)head_age_us : 0) + chip_age_us;
}

// One evaluation, from the read thread. cap_ms 0 is off: it never pauses,
// and it resumes a pause it was holding (the setting turned off mid-pause
// must not leave the encoder stopped). head_age_us is the oldest queued
// slice's age, or -1 where the ring is empty (the chip term alone can
// still trip: the backlog moved into the radio). Returns the actions for
// the caller to take now; the state is updated here.
static inline int ringcap_eval(ringcap_state *s, int cap_ms, int64_t head_age_us,
                               int depth, uint64_t chip_age_us, uint64_t now_us) {
    if (cap_ms <= 0) {
        if (!s->paused) return 0;
        s->paused = 0;
        return RINGCAP_RESUME;
    }
    uint64_t eff = ringcap_eff_age_us(head_age_us, chip_age_us);
    uint64_t cap_us = (uint64_t)cap_ms * 1000;
    if (!s->paused) {
        if (eff <= cap_us) return 0;
        s->paused = 1;
        s->pause_since_us = now_us;
        int act = RINGCAP_PAUSE;
        // Queue pressure the bitrate loop cannot see (it watches depth and
        // the chip queue on its own slow checks): a trip trims the rate at
        // once, rate-limited so a flapping pause cannot ratchet it to the
        // floor. The loop's own climb back up is unchanged.
        if (now_us - s->last_venc_down_us >= RINGCAP_VENC_DOWN_US) {
            s->last_venc_down_us = now_us;
            act |= RINGCAP_VENC_DOWN;
        }
        return act;
    }
    // Resume on a drained ring, with the effective age at most half the
    // cap so the next slice in does not re-trip at once.
    if (depth <= 1 && eff <= cap_us / 2) {
        s->paused = 0;
        return RINGCAP_RESUME;
    }
    return 0;
}

// The read thread's own steps of the rate - the climb towards the target, the
// trims at a backlog of its own and at a relay's, at a picture over the target's
// size, Ring Cap's at a trip - are
// paced by counting its passes, one a slice. With the input paused there are no
// slices, only the resume's empty looks every 2 ms: counted alone, a backlog of
// 10-15 would take the rate to its floor in some 280 ms. So paused, a step also
// waits until this long after the last one, whichever of them it was. A trip's
// trim that has to wait is the next one: no other takes its turn, so it comes at the
// first pass after those 100 ms (or a target's fall starts them again). That is
// all of the read thread's own; what is not one of them, and can come closer:
// - the target going down: followed at once, and the next step counts from it
// - the radio thread's, as the MCS falls (its set_bitrate hook, video_set_bitrate)
// - what the ground asks for (its command 0x26, video_scale_bitrate) and board.c's
//   debug bitrate
// - the send thread's trim at the radio's backlog: it comes with a slice sent,
//   once in 50 ms at the most, paused or not.
// (The Lite's encoder.c holds any two changes at one MCS 100 ms apart besides;
// the AR9311's has no such gate.)
#define RINGCAP_STEP_US 100000
typedef struct { uint64_t last_us; } ringcap_pace;
// A step now? Yes takes it: ask last, when everything else is for it.
static inline int ringcap_step(ringcap_pace *p, int paused, uint64_t now_us) {
    if (paused && now_us - p->last_us < RINGCAP_STEP_US) return 0;
    p->last_us = now_us;
    return 1;
}

// The send thread's backstop: with a cap on, a head slice this old drops
// its whole picture. Off, nothing is ever stale: today exactly.
static inline int ringcap_stale(int cap_ms, uint64_t head_age_us) {
    return cap_ms > 0 && head_age_us > RINGCAP_STALE_US;
}
