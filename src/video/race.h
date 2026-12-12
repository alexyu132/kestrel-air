// Race Mode (VIDEO > Race Mode, KA_CMD_RACE): the rung table, the
// share math and the air-local guard as pure logic the host tests can
// drive (tests/test_race.c), like video/ringcap.h. video.c owns the
// state and threads; radio.c owns the profile/retx requests.
//
// Rungs (design steps 1-2; R3/R4 later): R0 Race share 50% resend
// cap 2/off 4, R1 Cruise 42% cap 3/off 4 focus QP, R2 Weak 36%
// cap 4/off 2 focus QP (MCS/width caps are ground-led). Ring Cap
// 8 ms at every rung. Partial-picture concealment is design step 3
// and is NOT here.
#pragma once
#include <stdint.h>

typedef struct {
    int share_permille;   // of the MCS-table throughput
    int retx_cap_frames;
    int retx_off_frames;
    int focus_qp;
    int ring_cap_ms;
} race_rung_t;
static const race_rung_t race_rungs[3] = {
    {500, 2, 4, 0, 8},   // R0 Race
    {420, 3, 4, 1, 8},   // R1 Cruise
    {360, 4, 2, 1, 8},   // R2 Weak
};

// Today's share (strategy 0) as permille, the ceiling race never
// raises above: MCS -2 35% x82, -1 50% x82, >=0 70% x82.
static inline int race_base_permille(int mcs) {
    return mcs <= -2 ? 287 : mcs == -1 ? 410 : 574;
}

// The rung's share at this MCS, guard trim applied (permille of the
// rung share, floor 700): never above today's share at low MCS,
// never above the rung. Max Bitrate and the 40 Mbps ceiling are
// applied by the caller after, unchanged.
static inline int race_share_permille(int rung, int mcs, int trim_permille) {
    if (rung < 0 || rung > 2) return 0;
    int share = race_rungs[rung].share_permille;
    const int base = race_base_permille(mcs);
    if (share > base) share = base;
    if (trim_permille < 700) trim_permille = 700;
    if (trim_permille > 1000) trim_permille = 1000;
    return share * trim_permille / 1000;
}

// Bitrate Share A/B (run 44, VIDEO > Bitrate Share,
// KA_CMD_BITRATE_SHARE): a flat share of throughput for the
// bench A/B the round9 bitrate audit asked for, without the
// rest of a Race rung (no resend cap, Ring Cap or focus QP).
// 0 is CURRENT - today's strategy table, x82 and fps
// coefficient exactly. A requested permille (menu 500/420/
// 360, the R0/R1/R2 shares) bypasses strategy/x82/fps_coef
// like a rung, but is capped at today's share at this MCS,
// so it can only ever lower the target, never raise it at
// low MCS where flat 50% would exceed 35%x82. Race rungs
// win while active; Max Bitrate and the 40 Mbps ceiling
// still bind after, in the caller.
static inline int bitrate_share_permille(int requested, int mcs) {
    if (requested <= 0) return 0;
    const int base = race_base_permille(mcs);
    return requested < base ? requested : base;
}

// The resend cap actually in force on the air radio (run 48
// logging): a Race override (>= 0) wins; cleared (-1) or never
// sent (-2) leaves the Link Profile's - LOW LATENCY (0) caps at
// 2 frames/off 4, BALANCED/QUALITY are uncapped (-1: stock's
// retx_count watchdog). Profile unknown (-1, nothing applied
// yet) is -2, not a guessed cap. *off gets the off-frames.
static inline int retx_effective_cap(int profile, int override_cap,
                                     int override_off, int *off) {
    if (override_cap >= 0) { *off = override_off; return override_cap; }
    if (profile == 0) { *off = 4; return 2; }
    *off = 0;
    return profile < 0 ? -2 : -1;
}

// Air-local guard: reacts to queue pressure the ground's 100 ms
// score cannot see yet (retx-busy + ring head age/depth), trimming
// the share in steps. Rate-limited (one step per 500 ms: every trim
// retriggers the encoder's 0.7x drop, so steps must be sparse),
// floor 700 permille, slow recovery. Never raises above the rung.
typedef struct {
    int trim_permille;      // 700..1000
    uint64_t last_step_ms;
} race_guard;

static inline int race_guard_eval(race_guard *g, int64_t head_age_us, int depth,
                                  int retx_busy, int retx_flag_fresh,
                                  uint64_t now_ms) {
    if (!g->trim_permille) g->trim_permille = 1000;
    const int pressure = head_age_us > 8000 || depth >= 8 ||
                         retx_busy >= 2 || (retx_busy >= 1 && retx_flag_fresh);
    if (now_ms - g->last_step_ms < 500) return g->trim_permille;
    if (pressure && g->trim_permille > 700) {
        g->trim_permille -= 100;
        if (g->trim_permille < 700) g->trim_permille = 700;
        g->last_step_ms = now_ms;
    } else if (!pressure && g->trim_permille < 1000 &&
               head_age_us < 4000 && depth < 4 && !retx_busy) {
        g->trim_permille += 50;
        if (g->trim_permille > 1000) g->trim_permille = 1000;
        g->last_step_ms = now_ms;
    }
    return g->trim_permille;
}

// Guard trim across a rung change (run 37): an up-step keeps the
// learned trim - resetting it forgot queue pressure the guard had
// just measured and jumped share the full rung step into it;
// recovery rides the existing +50/500 ms path. Down-steps and
// fresh entry reset (share drops anyway / nothing learned).
static inline int race_guard_carry_trim(int old_rung, int new_rung,
                                        int trim_permille) {
    if (old_rung >= 0 && new_rung >= 0 && new_rung < old_rung)
        return trim_permille < 700 ? 700 : trim_permille > 1000 ? 1000
                                                                 : trim_permille;
    return 1000;
}
