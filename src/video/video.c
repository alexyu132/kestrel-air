// Video, as the stock air app sends it: each slice the encoder hands out
// (encoder.c) packed in stock's framing into the local packet ring (ring.c),
// and a sender thread writing the ring to radio socket port 3, its pace and
// the encoder's rate following the radio. Reverse-engineered from the stock
// app and checked against its traces.
//
// The packet around each slice, and which header bytes are ours, are in
// protocol/kestrel_air.h. With KA_FEAT_APCLOCK the radio clock in the header is
// taken when the encoder handed the slice out (stock: whole ms when the packet
// was built), so the ground, which reads the same clock, has the capture on its
// own clock: the stamp minus the encoder time (KA_H_T_ENC).
// With --imu the last slice of each picture carries, after the slice, the IMU
// samples taken since the previous picture as suffix-SEI NAL units (imu.c).
#include "video/video.h"
#include "video/internal.h"
#include "video/ring.h"
#include "video/ringcap.h"
#include "video/chipsample.h"
#include "video/qreorder.h"
#include "video/bytecap.h"
#include "video/link_fallback.h"
#include "video/stats.h"
#include "video/tdd_phase.h"
#include "camera/image.h"
#include "imu/imu.h"
#include "app/state.h"
#include "radio/frameclock.h"
#include "video/aptrack.h"
#include "ground/echo.h"
#include "ground/ground.h"
#include "radio/radio.h"
#include "kestrel_air.h"

#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "radio/radio.h"
#include "app/app.h"
#include "app/config.h"
#include "common/clock.h"
#include "app/settings.h"

#define HDR (KA_PKT_START + KA_HDR_LEN)
// Extras length is per packet (run114 echo): KA_EXT_LEN, or
// KA_EXT_LEN_ECHO on a picture's first slice while the echo is
// on, decided in the read thread before stream_get and carried
// in header byte KA_H_EXT_LEN for the send thread.
#define PKT_MAX 0x80000

int video_verbose;
int video_window = 1;   // --bb-window: unacknowledged video writes allowed (1 = stock)
volatile int video_stream_flag = -1;   // 1 got a packet, 0 a 50 ms wait came up empty

int width = 1920, height = 1080, fps = 100, src_fps = 100;   // fps: encoded, src_fps: sensor
pthread_mutex_t venc_mtx = PTHREAD_MUTEX_INITIALIZER;
volatile int venc_running, venc_kbps, venc_fps;
volatile int venc_recreate;      // ours: tune_poll asks the read loop for a new channel
int roi_cache[4] = { -1, -1, -1, -1 };
volatile uint32_t left_frames;   // encoder backlog, as the drop thread sees it
volatile int busy;               // bit1 local backlog, bit2 link down,
                                 // bit3 Ring Cap's pause (BUSY_RING_CAP).
                                 // RMW'd from the read thread (cache_monitor,
                                 // ring_cap_poll), the radio thread (video_link)
                                 // and read by the drop thread: update it only
                                 // with the __atomic_* builtins below, never
                                 // plain |= / &=.
static volatile int send_enabled = 1;
volatile int cmd_req, cmd_enable;   // send start / stop, taken by the read thread
uint16_t fc_bitmap = 0xffff;     // flow-control bitmap
static int fps_coef = 10;


// ---- Ring Cap (KA_CMD_RING_CAP, video/ringcap.h) ---------------------------
// Off (0) is today exactly: ring_cap_poll returns on the one volatile read,
// the send thread never drops a stale picture, and the write window is
// --bb-window's. The cap starts off at every start; only the ground's
// command turns it on, and only where its info said ringcap=1.
static volatile int ring_cap_ms;
static ringcap_state ringcap;              // the read thread's alone
static ringcap_pace rate_pace;             // and its last step of the rate
static int trim_owed;                      // a trip's trim, not taken yet
// A step of the read thread's now? Not while a trip's trim is owed: that one is next,
// or a climb that comes round again after 100 ms took each turn before it.
static int rate_step(uint64_t now_us) {
    return !trim_owed && ringcap_step(&rate_pace, ringcap.paused, now_us);
}
volatile unsigned ringcap_pauses, ringcap_pause_ms;
volatile unsigned ringcap_stale_pics, ringcap_stale_slices;
volatile unsigned ringcap_dropped_capture;
volatile unsigned ringcap_venc_downs;   // cap-trip trims (run 44 verdict)
// The chip TX queue's bytes ahead of the slice last sent, sampled by the
// send thread once that slice is out (video/chipsample.h): every 4 ms
// while the cap is on (it judges the age sum), and cap-off from the
// backlog check's existing ~50 ms round trip for the verdict lines
// (run 44), so off still costs no extra radio traffic.
static volatile int chip_bytes = -1;
static volatile uint64_t chip_sample_us;

// Link Fallback (KA_CMD_LINK_FALLBACK, video/link_fallback.h): the rung the ground's
// ladder holds, -1 off. Manual Ring Cap is stored apart and
// restored on Link Fallback off/link loss; while Link Fallback runs the effective cap
// is the rung's 8 ms. Focus QP is forced at R1/R2 by OR-ing into
// roi_update's want (ch0_focus_en itself is never written, so the
// manual Focus Mode restores itself). R0 does not force focus off:
// the pilot's Focus Mode stands there. Silence over 5 s falls to
// the R2-equivalent fail-safe (never R0, never full manual) until
// an explicit off, a fresh rung, or link loss.
static volatile int link_fallback_rung = -1;
static volatile uint64_t link_fallback_last_refresh_ms;
static volatile int link_fallback_failsafe;
static link_fallback_guard link_fallback_guard_state;
static volatile int link_fallback_trim_permille = 1000;

// The one Link Fallback ownership mutex (F3, video/link_fallback.h
// lf_own_*): serialises the slow lane's manual store+ownership
// check against the urgent lane's take/restore, for Ring Cap here
// and Link Profile in radio.c - unserialised, both sides could
// read the other's old value and the newest manual value was
// lost. Held only for state stores and the cheap effective
// publish (ring_cap_ms / lp_want / echo mirror): never across an
// ioctl, printf or roi_update, and never in the packet-build
// path - the read thread takes it only on a fail-safe transition
// in link_fallback_poll, not per slice. Getters stay volatile
// reads. Lock order: nothing else is taken while holding it.
static pthread_mutex_t lf_own_mtx = PTHREAD_MUTEX_INITIALIZER;
void link_fallback_own_lock(void) { pthread_mutex_lock(&lf_own_mtx); }
void link_fallback_own_unlock(void) { pthread_mutex_unlock(&lf_own_mtx); }
// Ring Cap ownership: manual vs the rung's 8 ms; ring_cap_ms
// mirrors effective for the lock-free readers.
static lf_own_state ring_own = { 0, 0, 0 };

// Echo state mirrors (run114): Link Fallback rung+failsafe and
// Byte Cap profile+scale each packed in one atomic word, updated
// at every existing write site of the underlying vars (helpers
// below), so the read thread samples a consistent pair at packet
// build with atomic loads only - no mutex/printf/cfg in the video
// path, write_mtx never taken here. If a future write site skips
// its publish, the echo state lags that change until the next
// publish; the sites are greppable by the var names.
static volatile uint32_t lf_echo_packed = 3;         // rung code (3 off) | failsafe<<2
static volatile uint32_t bytecap_echo_packed = 1000u << 2;  // profile | scale<<2
static void lf_echo_publish(void) {
    int r = link_fallback_rung;
    uint32_t code = r >= 0 && r <= 2 ? (uint32_t)r : 3;
    __atomic_store_n(&lf_echo_packed,
                     code | (link_fallback_failsafe ? 4u : 0u),
                     __ATOMIC_RELEASE);
}

// Publish ring_own.effective to the lock-free mirror; caller
// holds lf_own_mtx. Returns the previous mirror value so the
// caller can log the change after unlocking (no printf under
// the mutex).
static int ring_cap_publish_locked(void) {
    const int was = ring_cap_ms;
    ring_cap_ms = ring_own.effective;
    return was;
}
static void ring_cap_log(int was, int ms) {
    if (ms == was) return;
    if (ms) printf("video: ring cap %d ms\n", ms);
    else puts("video: ring cap off");
}
void video_set_ring_cap(int ms) {
    ms = ms <= 0 ? 0 : ms > 25 ? 25 : ms;
    link_fallback_own_lock();
    const int owned = lf_own_manual_store(&ring_own, ms);
    const int was = ring_cap_publish_locked();
    link_fallback_own_unlock();
    if (owned)
        printf("video: ring cap %d ms stored (Link Fallback owns it until off)\n", ms);
    else
        ring_cap_log(was, ms);
}
int video_ring_cap_ms(void) { return ring_cap_ms; }

// Queue Reorder + Predictive MCS shadows (run 66): both start OFF
// every start, never saved air-side; only the ground's saved
// settings turn them on, and only where the info said qreorder=1 /
// predict=1. OFF is today exactly: no snapshot calls, no extra log
// lines. SHADOW actuates nothing - the ring stays FIFO, no header
// byte changes, no bitrate scale or MCS cap exists to apply - and a
// profile above SHADOW clamps to SHADOW, so actuation cannot be
// reached from a ground that offers it early.
static volatile int queue_reorder_profile;   // 0 OFF, 1 SHADOW
static volatile int predict_profile;         // 0 OFF, 1 SHADOW (ground runs it)
void video_set_queue_reorder(int profile) {
    profile = qreorder_clamp(profile);
    if (profile != queue_reorder_profile)
        printf("video: queue reorder %s (shadow only, FIFO untouched)\n",
               profile ? "SHADOW" : "off");
    queue_reorder_profile = profile;
}
int video_queue_reorder(void) { return queue_reorder_profile; }
void video_set_predict(int profile) {
    profile = qreorder_clamp(profile);
    if (profile != predict_profile)
        printf("video: predictive MCS %s (ground shadow; air actuates nothing)\n",
               profile ? "SHADOW" : "off");
    predict_profile = profile;
}
int video_predict(void) { return predict_profile; }

// Byte Cap: SOFT/HARD actuate (avg half capacity + peak cap,
// scale earned per picture in radio_tgt_bitrate); legacy
// stored SHADOW=1 is now SOFT, garbage coerces to OFF, never
// HARD. Starts OFF every start, never saved air-side; only
// the ground's saved setting turns it on, and only where the
// info said bytecap=1. The knee/floor grid snapshot below is
// counterfactual evidence only and actuates nothing. Picture
// bytes accumulate in every mode (OFF is the bytecap5s A/B
// baseline) in byte_cap_accum (bytecap.h): a lost frame_end
// drops the partial at the next picture's pts boundary
// (carry_drops) instead of inflating it, and a profile change
// or venc recreate resets the earned scale to 1000.
static volatile int byte_cap_profile;   // 0 OFF, 1 SOFT, 2 HARD
static volatile int byte_cap_scale_permille = 1000;
static volatile unsigned byte_cap_spills, byte_cap_pics;
static bytecap_accum byte_cap_accum = { .scale_permille = 1000 };
// 5 s effectiveness window (bytecap.h): fed per completed
// picture in every mode, taken/reset by the stats print and
// reset on a profile change so modes never mix in one line.
static bytecap_window byte_cap_win = { .scale_min = 1000 };
static void bytecap_echo_publish(void) {
    __atomic_store_n(&bytecap_echo_packed,
                     (uint32_t)(byte_cap_profile & 3) |
                         (uint32_t)(byte_cap_scale_permille & 0x3ff) << 2,
                     __ATOMIC_RELEASE);
}
static pthread_mutex_t byte_cap_win_mtx = PTHREAD_MUTEX_INITIALIZER;
void video_set_byte_cap(int profile) {
    profile = bytecap_clamp(profile);
    if (profile != byte_cap_profile)
        printf("video: byte cap %s (avg half capacity, peak cap 90%% frame, predictive)\n",
               profile ? bytecap_mode_name(profile) : "off");
    if (profile != byte_cap_profile) {
        bytecap_accum_reset(&byte_cap_accum);
        byte_cap_spills = byte_cap_pics = 0;
        byte_cap_scale_permille = byte_cap_accum.scale_permille;
        pthread_mutex_lock(&byte_cap_win_mtx);
        bytecap_win_reset(&byte_cap_win);
        pthread_mutex_unlock(&byte_cap_win_mtx);
    }
    byte_cap_profile = profile;
    bytecap_echo_publish();
}
int video_byte_cap(void) { return byte_cap_profile; }
int video_byte_cap_scale(void) { return byte_cap_scale_permille; }
void video_byte_cap_counts(unsigned *spills, unsigned *pics) {
    *spills = byte_cap_spills; *pics = byte_cap_pics;
}
void video_byte_cap_window_take(bytecap_window *out) {
    pthread_mutex_lock(&byte_cap_win_mtx);
    *out = byte_cap_win;
    bytecap_win_reset(&byte_cap_win);
    pthread_mutex_unlock(&byte_cap_win_mtx);
}
int video_link_fallback_rung(void) { return link_fallback_rung; }
int video_link_fallback_trim(void) { return link_fallback_trim_permille; }
int video_link_fallback_focus(void) { return link_fallback_rung >= 1; }

static void link_fallback_restore(const char *why) {
    // Ownership transition under lf_own_mtx (F3): rung/failsafe,
    // echo mirror, trim and the manual ring-cap restore are one
    // serial step against a slow-lane manual store; the radio
    // profile restore, roi and logs run after unlocking.
    link_fallback_own_lock();
    if (link_fallback_rung < 0) {
        link_fallback_own_unlock();
        return;
    }
    link_fallback_rung = -1;
    link_fallback_failsafe = 0;
    lf_echo_publish();
    link_fallback_trim_permille = 1000;
    link_fallback_guard_state.trim_permille = 1000;
    const int manual = lf_own_restore(&ring_own);
    const int was = ring_cap_publish_locked();
    link_fallback_own_unlock();
    ring_cap_log(was, manual);
    radio_link_fallback_off();
    roi_update(1);
    printf("video: link fallback mode off (%s) - manual ring cap %d ms, profile and share restored\n",
           why, manual);
}
void video_link_fallback_set(int rung) {
    if (rung == 0xff) { link_fallback_restore("ground off"); return; }
    if (rung < 0 || rung > 2) {
        printf("video: link fallback rung %d refused (0/1/2, 0xff off)\n", rung);
        return;
    }
    // Take/refresh under lf_own_mtx (F3), as restore: a slow-lane
    // manual store either lands before the take (stored, rung cap
    // effective) or after it (stored only), never applies over it.
    link_fallback_own_lock();
    link_fallback_last_refresh_ms = mono_ms();
    const int changed = rung != link_fallback_rung || link_fallback_failsafe;
    const int old_rung = link_fallback_rung;
    link_fallback_rung = rung;
    link_fallback_failsafe = 0;
    lf_echo_publish();
    int was = ring_cap_ms;
    if (changed) {
        // Carry guard trim across up-steps (run 37, link_fallback.h).
        link_fallback_trim_permille = link_fallback_guard_carry_trim(old_rung, rung, link_fallback_trim_permille);
        link_fallback_guard_state.trim_permille = link_fallback_trim_permille;
        link_fallback_guard_state.last_step_ms = 0;
        lf_own_take(&ring_own, link_fallback_rungs[rung].ring_cap_ms);
        was = ring_cap_publish_locked();
    }
    link_fallback_own_unlock();
    if (!changed) {
        // 1 Hz refresh: re-apply the radio wants only (no ring,
        // roi or log). Deduped on want in radio.c, so the steady
        // state is a mutex and compares; a want/applied
        // divergence (a dropped stale apply, a refused ioctl
        // inside its retry budget) heals here instead of waiting
        // for the next rung change that may never come - the
        // stale-rung timeline in link_fallback.h.
        radio_link_fallback_rung(rung);
        return;
    }
    ring_cap_log(was, link_fallback_rungs[rung].ring_cap_ms);
    radio_link_fallback_rung(rung);
    roi_update(1);   // focus QP now, not at the next bitrate change
    printf("video: link fallback R%d (share %d permille, resend cap %d/off %d, ring cap %d ms, focus %s)\n",
           rung, link_fallback_rungs[rung].share_permille, link_fallback_rungs[rung].retx_cap_frames,
           link_fallback_rungs[rung].retx_off_frames, link_fallback_rungs[rung].ring_cap_ms,
           link_fallback_rungs[rung].focus_qp ? "on" : "manual");
}
// Expiry + guard, from ring_cap_poll (the read thread, per slice;
// Link Fallback forces Ring Cap 8 so the poll runs while it is on).
// The per-slice path is lock-free volatile reads; lf_own_mtx is
// taken only on the fail-safe transition itself (F3), never at
// packet build.
static void link_fallback_poll(int64_t head_age_us, int depth) {
    if (link_fallback_rung < 0) return;
    const uint64_t now = mono_ms();
    if (!link_fallback_failsafe && now - link_fallback_last_refresh_ms > 5000) {
        link_fallback_own_lock();
        const int take = link_fallback_rung >= 0 && !link_fallback_failsafe &&
                         now - link_fallback_last_refresh_ms > 5000;
        int was = ring_cap_ms;
        if (take) {
            link_fallback_failsafe = 1;
            link_fallback_rung = 2;
            lf_echo_publish();
            lf_own_take(&ring_own, link_fallback_rungs[2].ring_cap_ms);
            was = ring_cap_publish_locked();
        }
        link_fallback_own_unlock();
        if (take) {
            ring_cap_log(was, link_fallback_rungs[2].ring_cap_ms);
            radio_link_fallback_rung(2);
            roi_update(1);
            puts("video: link fallback refresh silent 5 s - R2 fail-safe until off/link loss");
        }
    }
    int busy = 0, fresh = 0;
    radio_retx_snapshot(&busy, &fresh);
    const int trim = link_fallback_guard_eval(&link_fallback_guard_state, head_age_us, depth,
                                     busy, fresh, now);
    if (trim != link_fallback_trim_permille) {
        link_fallback_trim_permille = trim;
        printf("video: link fallback guard trim %d permille (head %.1f ms, depth %d, retx busy %d)\n",
               trim, head_age_us > 0 ? head_age_us / 1000.0 : 0.0, depth, busy);
    }
}

// write_nowait under the same toggle: with the cap on, up to four writes
// may be unacknowledged, so the drain rate rises exactly when the ring is
// backed up (bbc_write_async is synchronous in ar_libre for now, so today
// this changes nothing on the wire; the window is wired for when it
// pipelines). --bb-window above that still wins, cap or not.
int video_send_window(void) {
    return video_window > 1 ? video_window : ring_cap_ms > 0 ? 4 : 1;
}

// The cap's evaluation, on the read thread beside cache_monitor (once per
// slice out of the encoder). A pause is applied at once here, not left to
// the drop thread's 10 ms poll: the busy bit is set first so the drop
// thread holds the same state (its local enabled flag can lag a direct
// toggle, but it only ever drives the input towards what busy says, so
// the two converge), then venc_input_enable under venc_mtx, as the drop
// thread calls it. A resume enables directly only where nothing else
// holds the input paused.
static void ring_cap_poll(void) {
    int cap = ring_cap_ms;
    if (!cap && !ringcap.paused) { trim_owed = 0; return; }   // off, and holding nothing: today
    uint64_t now = mono_us();
    uint64_t head_t = 0;
    int64_t head_age = ring_head_t_got(&head_t) && now > head_t
                           ? (int64_t)(now - head_t) : -1;
    link_fallback_poll(head_age, ring_count());
    int chip = chip_bytes;
    uint64_t chip_age = chip >= 0 && now - chip_sample_us < 50000
                            ? ringcap_chip_age_us(chip, radio_tgt_bitrate(), fps) : 0;
    int act = ringcap_eval(&ringcap, cap, head_age, ring_count(), chip_age, now);
    if (act & RINGCAP_VENC_DOWN) trim_owed = 1;
    if (!act && !trim_owed) return;
    static uint64_t last_log_us;
    int log_it = now - last_log_us >= 1000000;   // trip lines at most 1/s
    if (act & RINGCAP_PAUSE) {
        __atomic_or_fetch(&busy, BUSY_RING_CAP, __ATOMIC_RELAXED);
        if (venc_running) {
            pthread_mutex_lock(&venc_mtx);
            if (venc_running) venc_input_enable(0);
            pthread_mutex_unlock(&venc_mtx);
        }
        __atomic_add_fetch(&ringcap_pauses, 1, __ATOMIC_RELAXED);
        if (log_it) {
            last_log_us = now;
            printf("video: ring cap %d ms: input paused, head %.1f ms, chip %.1f ms, depth %d\n",
                   cap, head_age > 0 ? head_age / 1000.0 : 0.0, chip_age / 1000.0,
                   ring_count());
        }
    }
    // The trip's trim, the input paused by now: one of the steps (ringcap_step),
    // so where the last was less than 100 ms ago it comes when that is up, or
    // with the resume.
    if (trim_owed && ringcap_step(&rate_pace, ringcap.paused, now)) {
        trim_owed = 0;
        __atomic_add_fetch(&ringcap_venc_downs, 1, __ATOMIC_RELAXED);
        venc_down(6);
    }
    if (act & RINGCAP_RESUME) {
        uint64_t held_ms = (now - ringcap.pause_since_us) / 1000;
        __atomic_add_fetch(&ringcap_pause_ms, (unsigned)held_ms, __ATOMIC_RELAXED);
        int rest = __atomic_and_fetch(&busy, ~BUSY_RING_CAP, __ATOMIC_RELAXED);
        if (!rest && left_frames < 6 && venc_running) {
            pthread_mutex_lock(&venc_mtx);
            if (venc_running) venc_input_enable(1);
            pthread_mutex_unlock(&venc_mtx);
        }
        if (log_it) {
            last_log_us = now;
            printf("video: ring cap: input resumed after %llu ms, depth %d\n",
                   (unsigned long long)held_ms, ring_count());
        }
    }
}

// The local backlog marks the send path
// busy (the drop thread then pauses the encoder) or trims the bitrate.
static void cache_monitor(void) {
    static int cnt5;
    const uint64_t now = mono_us();
    int n = ring_count();
    if (n >= 16) {
        __atomic_or_fetch(&busy, 2, __ATOMIC_RELAXED);
    } else if (n >= 10) {
        if (!(fc_bitmap & 8)) return;
        const int step = cnt5 == 0 && rate_step(now);
        if (step) {
            if (video_verbose) printf("video: bitrate down, %d pictures queued in the encoder\n", n);
            venc_down(1);
        }
        if (cnt5 || step) cnt5 = (cnt5 + 1) % 5;
    } else {
        __atomic_and_fetch(&busy, ~2, __ATOMIC_RELAXED);
    }
    // Through a relay, its own video backlog counts too.
    if (radio_relay_mode()) {
        static int c;
        int fb = venc_fps ? radio_tgt_bitrate() * 128 / venc_fps : 0;
        int v = radio_relay_vbuf();
        if (fb && v > 3 * fb) {
            __atomic_or_fetch(&busy, 2, __ATOMIC_RELAXED);
        } else if (fb && v > fb * 11 / 10) {
            if (video_verbose) printf("video: bitrate down, local backlog (%d)\n", c);
            if (c > 3 && rate_step(now)) { c = 0; venc_down(1); }
            c++;
        }
    }
}

// The radio clock: now - offset, the offset (now - AP time) refreshed every
// 2 s and averaged over ten samples.
static uint32_t radio_offset(uint32_t now) {
    static uint32_t last, off, samples[10];
    static int n, idx, reconnects = -1;
    if (last && now - last < 2000) return off;
    last = now;
    if (reconnects != radio_reconnect_count()) { reconnects = radio_reconnect_count(); n = 0; }
    uint32_t ap;
    if (radio_wireless_time(&ap) != 0) return off;
    uint32_t o = now - ap;
    if (n < 3) {
        for (int i = 0; i < 10; i++) samples[i] = o;
        n++;
        off = o;
    } else {
        samples[++idx % 10] = o;
        uint64_t sum = 0;
        for (int i = 0; i < 10; i++) sum += samples[i];
        off = (uint32_t)(sum / 10);
    }
    return off;
}

// Ours (KA_FEAT_APCLOCK): the radio clock against CLOCK_MONOTONIC in us, for
// stamps finer than its whole ms. A sample is the middle of the request minus
// the middle of the ms it answered; a slow answer (over 2 ms) is skipped. One
// a second, averaged 1/8 per sample, started again on a jump of over 20 ms or
// a reconnect: a new link is a new clock. 0 until the first sample.
// It keeps reading while the frame clock is good too, though nothing uses
// it then: left alone through minutes of good clock its offset drifts some
// 10-20 us a second, and when the frame clock lets go the stamps would start
// from that stale offset and take ~10 s of 1/8 steps to come back - a step
// the ground sees in its latency and screen-sync figures.
static int ap_valid;
static int64_t ap_off_us;
static void ap_track(int clock_ok);

// The radio clock at our time t, us: on the frame's edges when they are
// known (radio/frameclock.c), else from the ms readings below. 0: known. The
// ground reads its own radio's edges the same way, so the two agree to some
// 10-20 us instead of drifting apart between ms re-syncs.
static int ap_at(uint64_t t, uint64_t *ap) {
    if (frameclock_ap_us(t, ap) == 0) { ap_track(1); return 0; }
    ap_track(0);
    if (!ap_valid) return -1;
    *ap = t - (uint64_t)ap_off_us;
    return 0;
}

static void ap_track(int clock_ok) {
    static uint64_t last;
    static int reconnects = -1;
    uint64_t t0 = mono_us();
    if (!ap_track_due(ap_valid, clock_ok, t0, last)) return;
    last = t0;
    if (reconnects != radio_reconnect_count()) { reconnects = radio_reconnect_count(); ap_valid = 0; }
    uint32_t ap;
    if (radio_wireless_time(&ap) != 0) return;
    uint64_t t1 = mono_us();
    if (t1 - t0 > 2000) return;
    int64_t o = (int64_t)((t0 + t1) / 2) - ((int64_t)ap * 1000 + 500);
    if (!ap_valid || o - ap_off_us > 20000 || o - ap_off_us < -20000) {
        ap_off_us = o;
        ap_valid = 1;
    } else {
        ap_off_us += (o - ap_off_us) / 8;
    }
}

static void *read_thread(void *arg) {
    (void)arg;
    static uint8_t stash[0x7d000];
    uint32_t stash_len = 0, p_bytes = 0;
    uint16_t seq = 0;
    int cnt = 0, slice_idx = 0, first = 1;
    uint8_t *pkt = NULL;
    uint32_t coef_t = 0;

    for (;;) {
        if (cmd_req) {
            if (!cmd_enable) {
                if (venc_running) venc_stop_destroy();
                roi_cache[0] = -1;
                send_enabled = 0;
            } else {
                send_enabled = 1;
            }
            cmd_req = 0;
        }
        if (!send_enabled) { usleep(10000); continue; }
        if (!radio_connected()) {
            if (venc_running) {
                venc_stop_destroy();
                ring_flush(2500);
                shared.stream_pause = 1;
                roi_cache[0] = -1;
            }
            __atomic_and_fetch(&busy, ~2, __ATOMIC_RELAXED);
            usleep(20000);
            continue;
        }
        if (!venc_running) {
            if (shared.stream_pause) { usleep(20000); continue; }
            ring_flush(1500);
            int tgt = radio_tgt_bitrate();
            tune_poll();       // ours: a corrected tune file counts at once
            // Hold venc_mtx across the create: video_set_strips() reads
            // venc_running/nstrips and publishes strips_wanted under it,
            // and venc_create() reads strips_wanted here while venc_start()
            // publishes venc_running. Without this a strips ask landing
            // mid-create is lost: it sees venc_running == 0, sets no
            // recreate, and the channel just built runs the old count.
            // Nothing in venc_create/venc_start takes venc_mtx, and the
            // 100 ms refuse sleep stays outside the lock, so this cannot
            // deadlock or stall the radio thread beyond the create itself.
            pthread_mutex_lock(&venc_mtx);
            venc_recreate = 0;
            int created = venc_create((int)(tgt * 0.8)) == 0 && venc_start() == 0;
            pthread_mutex_unlock(&venc_mtx);
            if (created) {
                roi_update(1);
            } else {
                usleep(100000);   // refused (a bad tune value?): not a busy loop
            }
            cnt = 0;
            first = 1;
            stash_len = 0;
            slice_idx = 0;        // ours: the new channel starts a new picture
            p_bytes = 0;
            // Fresh channel: drop any partial picture and the
            // scale it (or its predecessor) earned - a stale
            // scale must not price the new channel (L14).
            bytecap_accum_reset(&byte_cap_accum);
            byte_cap_scale_permille = byte_cap_accum.scale_permille;
            bytecap_echo_publish();
            continue;
        }

        tune_poll();
        if (venc_recreate && slice_idx == 0) {   // ours: a new channel, between pictures
            venc_recreate = 0;
            if (venc_running) {
                venc_stop_destroy();
                roi_cache[0] = -1;
            }
            continue;
        }

        // The rate: up by 512 kbps at a time towards the target, down to
        // 70% of it at once.
        int cur = venc_kbps, want = radio_tgt_bitrate();
        if (cur < want) {
            cnt++;
            if ((cnt == 1 || cnt > (first ? 20 : 48)) && rate_step(mono_us())) {
                if (radio_retx_too_many()) {
                    int nk = (int)((double)cur - (double)want * 0.1);
                    if (nk >= want / 2) set_venc_bitrate(0, nk, 3);
                } else {
                    set_venc_bitrate(0, cur + 512 < want ? cur + 512 : want, 3);
                }
                cnt = 1;
            }
        } else if (want < cur) {
            // The target itself went down (the link's rate, a cap): followed at
            // once, paused or not, and the next step counts from it.
            rate_pace.last_us = mono_us();
            set_venc_bitrate(0, video_byte_cap() ? want : (int)(want * 0.7), 4); // bytecap: no 0.7 undershoot under SOFT floor
            cnt = 0;
        } else {
            roi_update(1);
            cnt = 0;
        }

        // Ring Cap first: it needs no packet room, and a full ring (the
        // reserve below failing) is exactly when its pause must trip.
        ring_cap_poll();
        if (!pkt && !(pkt = ring_reserve(PKT_MAX))) { usleep(2000); continue; }
        cache_monitor();
        vframe f = {0};
        // Echo (run114): this packet's extras length, decided
        // before stream_get from slice_idx + echo_on - the payload
        // offset moves with it, so it cannot be decided after the
        // slice lands. First slice of each picture (slice_idx 0,
        // strip or whole-picture) carries ECHO,XOR,TOTAL at ext
        // 20 while on; everything else, and everything while off,
        // is ext 12 byte-identical to before. pkt may be retained
        // across a failed get / parameter-set stash: slice_idx is
        // unchanged then and the payload region is rewritten, so
        // an echo toggle in between stays consistent.
        const int ext = echo_ext_len(slice_idx, echo_is_on());
        uint8_t *payload = pkt + HDR + ext;
        // While Ring Cap holds the input paused, wake often to re-evaluate
        // the resume: at the usual 50 ms the ring could sit drained with
        // the encoder still stopped. Unpaused (and always, cap off) the
        // wait is today's 50 ms.
        const uint64_t t_ask = mono_us();
        int r = stream_get(payload + stash_len, PKT_MAX - HDR - ext - 4 - stash_len, &f,
                           ringcap.paused ? 2 : 50);
        uint64_t t_got = mono_us();
        if (r < 1) {
            // Paused, an empty wait is what is expected, and the wait
            // was the 2 ms: 5 more here made the resume check, and a
            // strip still coming out of the encoder, wait up to 7. Not
            // where the read came back at once - this thread is FIFO.
            if (r == 0 && ringcap.paused && t_got - t_ask >= 1000) continue;
            shared.venc_get_fail++;
            usleep(5000);
            continue;
        }
        first = 0;
        if (f.type == 3) {                   // parameter sets: in front of the keyframe
            if (stash_len + f.len < sizeof(stash)) {
                memcpy(stash + stash_len, payload + stash_len, f.len);
                stash_len += f.len;
            } else {
                stash_len = 0;
            }
            continue;
        }
        uint32_t len = f.len;
        if (f.type == 1 && stash_len) {
            memcpy(payload, stash, stash_len);
            len += stash_len;
        } else if (stash_len) {
            memmove(payload, payload + stash_len, f.len);
        }
        stash_len = 0;
        if (slice_idx == 0) seq++;

        // Ours: after the picture's last slice, the IMU samples as SEI NAL
        // units. plen is what goes on the radio; len stays the video's own.
        uint32_t plen = len;
        if (f.frame_end && imu_dev && len + 512 < PKT_MAX - HDR - (uint32_t)ext - 4)
            plen += imu_sei(payload + len, PKT_MAX - HDR - ext - 4 - len, f.pts, seq);

        uint32_t now = raw_ms();
        uint8_t *h = pkt + 4;
        memset(pkt, 0, HDR + ext);
        h[KA_H_TYPE] = (uint8_t)f.type;
        memcpy(h + KA_H_LEN, &plen, 4);
        h[KA_H_FPS] = (uint8_t)fps;
        memcpy(h + KA_H_PIC, &seq, 2);
        uint16_t w16 = (uint16_t)width, h16 = (uint16_t)height;
        memcpy(h + KA_H_WIDTH, &w16, 2);
        memcpy(h + KA_H_HEIGHT, &h16, 2);
        memcpy(h + KA_H_PTS, &f.pts, 8);
        uint32_t rt;
        if (lat_info()) {
            // Ours: the radio clock when the encoder handed the slice out, to 1/256 ms.
            uint64_t ap = 0;
            if (ap_at(t_got, &ap) == 0) {
                rt = (uint32_t)(ap / 1000);
                h[KA_H_APFRAC] = (uint8_t)(ap % 1000 * 256 / 1000);
            } else {
                rt = now - radio_offset(now), h[KA_H_APFRAC] = 128;
            }
        } else {
            rt = now - radio_offset(now);
        }
        memcpy(h + KA_H_RADIO_MS, &rt, 4);
        h[KA_H_CAP_MS] = (uint8_t)(now - (uint32_t)(f.pts / 1000));
        h[KA_H_EXT_LEN] = (uint8_t)ext;
        h[KA_H_SLICE] = (uint8_t)(slice_idx & KA_SLICE_INDEX) | (f.strip ? KA_SLICE_STRIP : 0);
        if (f.strip) h[KA_H_STRIP_OV] = (uint8_t)f.strip_ov;
        if (!f.frame_end) {
            h[KA_H_SLICE] |= KA_SLICE_MORE;
            if (++slice_idx > KA_SLICE_INDEX) printf("video: slice index %d\n", slice_idx);
        } else {
            h[KA_H_SLICE] |= KA_SLICE_LAST;
            slice_idx = 0;
        }
        h[KA_H_SET_FPS] = (uint8_t)cfg_get("ch0_fps", 120);
        if (lat_info()) {
            uint64_t enc = t_got > f.pts ? (t_got - f.pts) / 10 : 0;
            ka_put_t10(h + KA_H_T_ENC, enc);
            if (f.frame_end) {
                double period = 0, phase = 0; unsigned gen = 0;
                uint64_t ap = 0;
                if (frameclock_frame(&period, &phase, &gen) == 0 &&
                    ap_at(t_got, &ap) == 0) {
                    tstat_phase(ap, period);
                }
            }
            h[KA_H_TAG] = KA_TAG;    // the version message is only sent in some states: say it here too
            h[KA_H_PROTO] = KA_PROTOCOL;
            h[KA_H_FEAT] = video_features();
        }
        uint32_t x = ka_xor32(payload, plen);
        uint8_t *e = pkt + HDR;
        if (ext == KA_EXT_LEN_ECHO) {
            // Sampled at packet build, atomic loads only: the
            // dispatch-completed record (echo.h) and the packed
            // Link Fallback / Byte Cap mirrors. ECHO first, then
            // XOR, then the zero TOTAL slot the send thread fills.
            const uint64_t record = echo_record_load();
            const uint32_t lf = __atomic_load_n(&lf_echo_packed,
                                                __ATOMIC_ACQUIRE);
            const uint32_t bc = __atomic_load_n(&bytecap_echo_packed,
                                                __ATOMIC_ACQUIRE);
            const uint16_t state = echo_state_pack(
                (int)(bc >> 2), (lf & 3) == 3 ? -1 : (int)(lf & 3),
                (lf & 4) != 0, (int)(bc & 3), echo_record_valid(record));
            echo_tlv_build(e, record, state);
            e += KA_ECHO_TLV_LEN;
        }
        e[0] = 6; e[1] = KA_EXT_XOR;
        memcpy(e + 2, &x, 4);
        // Queue Reorder shadow (run 66): at strip 0/1 put, snapshot
        // the ring composition ahead of it (prev picture's bottom
        // strips queued vs in flight) and price the overtakeable
        // bytes at the target rate. SHADOW only; OFF takes no
        // snapshot and the descriptor carries opp 0 / chip -2 (no
        // snapshot), which the sender's accumulation skips.
        const int strip_idx = f.strip ? (h[KA_H_SLICE] & KA_SLICE_INDEX) : -1;
        uint64_t qr_opp_us = 0;
        int qr_chip = -2;
        if (queue_reorder_profile && strip_idx >= 0 && strip_idx <= 1) {
            const qreorder_snap snap = ring_snapshot_ahead(seq);
            const int tgt = radio_tgt_bitrate();
            const uint64_t opp = qreorder_opp_us(snap.queued_bytes, tgt);
            // Chip context: the sample Ring Cap maintains, fresh
            // under 50 ms, else -1 (unknown, never chip-ok).
            const int chip = chip_sample_us && t_got > chip_sample_us &&
                                     t_got - chip_sample_us < 50000
                                 ? chip_bytes : -1;
            const int allow = ringcap_allowance_bytes(tgt, fps > 0 ? fps : venc_fps);
            tstat_qreorder_snap(strip_idx, opp, snap.queued_bytes,
                                snap.inflight_bytes, chip,
                                qreorder_chip_ok(chip, allow), snap.trunc);
            if (strip_idx == 0) { qr_opp_us = opp; qr_chip = chip; }
        }
        // Byte Cap: SOFT/HARD actuate via the peak scale earned
        // at frame_end below (radio_tgt_bitrate prices the next
        // picture with it). At strip 0's put, also snapshot the
        // queue state the counterfactual knee/floor grid would
        // price (eff-age: ring head age + chip age-equivalent,
        // the Ring Cap terms; chip fresh under 50 ms cap-on /
        // 150 ms cap-off, else invalid - unknown, never treated
        // as empty); the grid is evidence only, OFF takes no
        // snapshot.
        { // whole-picture too: scale re-earned every picture.
          // Picture bytes accumulate in every mode (OFF is the
          // bytecap5s A/B baseline), keyed by f.pts: all strips
          // of a picture share it and the next picture's is
          // greater, so a lost frame_end drops the partial at
          // the boundary (carry_drops) instead of inflating
          // this picture. seq/strip_idx cannot key it - both
          // derive from slice_idx, reset only by frame_end.
            if (byte_cap_profile && strip_idx == 0) {
                uint64_t head_t = 0;
                const int64_t head_age =
                    ring_head_t_got(&head_t) && t_got > head_t
                        ? (int64_t)(t_got - head_t) : 0;
                const uint64_t fresh_us = ring_cap_ms > 0 ? 50000 : 150000;
                const int chip = chip_sample_us && t_got > chip_sample_us &&
                                         t_got - chip_sample_us < fresh_us
                                     ? chip_bytes : -1;
                const int64_t eff_age = chip >= 0
                    ? (int64_t)ringcap_eff_age_us(
                          head_age,
                          ringcap_chip_age_us(chip, radio_tgt_bitrate(),
                                              fps > 0 ? fps : venc_fps))
                    : -1;
                tstat_bytecap_snap(seq, eff_age, chip, ring_count());
            }
            // Peak accounting prices the whole packet, echo
            // extras included (HDR+ext+plen+4): an echo picture
            // earns its scale on bytes actually sent. The
            // average half-capacity cap in radio_tgt_bitrate
            // subtracts no overhead, so the echo's 8 B/picture
            // spills past the average cap into resend headroom -
            // labelled here, no new subtraction (run114).
            if (byte_cap_profile)
                tstat_bytecap_put(seq, HDR + ext + plen + 4, f.frame_end);
            if (bytecap_accum_add(&byte_cap_accum, f.pts,
                                  HDR + ext + plen + 4)) {
                pthread_mutex_lock(&byte_cap_win_mtx);
                byte_cap_win.carry_drops++;
                pthread_mutex_unlock(&byte_cap_win_mtx);
            }
            if (f.frame_end) {
                const int thr = radio_throughput();
                const int cap = bytecap_frame_cap_bytes(
                    thr, fps > 0 ? fps : venc_fps);
                const int pic_bytes = bytecap_accum_finish(
                    &byte_cap_accum, cap, byte_cap_profile);
                byte_cap_scale_permille = byte_cap_accum.scale_permille;
                bytecap_echo_publish();
                byte_cap_pics++;
                if (cap > 0 && pic_bytes > cap)
                    byte_cap_spills++;
                bytecap_pic pic = {
                    .pic_bytes = pic_bytes,
                    .frame_cap_bytes = cap,
                    .scale_permille = byte_cap_scale_permille,
                    .thr_kbps = thr,
                };
                radio_bytecap_rates(&pic.cap_kbps,
                                    &pic.avg_pre_peak_kbps, &pic.tgt_kbps);
                pthread_mutex_lock(&byte_cap_win_mtx);
                bytecap_win_add(&byte_cap_win, byte_cap_profile, &pic);
                pthread_mutex_unlock(&byte_cap_win_mtx);
            }
        }
        ring_put(pkt, HDR + ext + plen + 4, t_got, seq, strip_idx, f.type,
                 qr_opp_us, qr_chip);
        pkt = NULL;

        // fps_coef: at 50/60 fps, long exposures lower the target.
        int cf = cfg_get("ch0_fps", 120);
        if (f.frame_end && now - coef_t >= 100) {
            coef_t = now;
            if (cf != 50 && cf != 60) {
                fps_coef = 10;
            } else {
                image_isp_info isp;
                image_get_info(&isp);
                uint32_t lim = cf == 50 ? 20000 : 16667;
                if (isp.exp_time_us > lim + 5000 || fps_coef == 10) {
                    int c = (int)((isp.exp_time_us * 10 + lim / 20) / lim);
                    if (c >= 13 && c != fps_coef) {
                        fps_coef = c;
                        fc_bitmap = c < 15 ? 0xffff : 0;
                    }
                } else {
                    fps_coef = 10;
                    fc_bitmap = 0xffff;
                }
            }
            radio_set_fps_coef(fps_coef);
        }
        // An oversized P-frame (over 1.2x the average frame) trims the rate.
        if ((fc_bitmap & 2) && f.type != 1) {
            p_bytes += len;
            if (f.frame_end) {
                int tgt = radio_tgt_bitrate();
                uint32_t lim = (uint32_t)((int)(tgt / (fps * 8.0) * 1024.0)) * 12 / 10;
                if (p_bytes > lim && rate_step(mono_us())) {
                    if (video_verbose) printf("video: bitrate down, picture of %u bytes over the target %u\n", p_bytes, lim);
                    venc_down(1);
                }
                p_bytes = 0;
            }
        }
    }
    return NULL;
}

// ---- sending ---------------------------------------------------------------

// With a send window above 1 (--bb-window, or Ring Cap on): send without
// waiting for this packet's acknowledgement (the radio acknowledges in
// order; only the window limit makes us wait).
// Both: the bytes the radio has queued, less than n where the rest failed, or -1.
static int stream_send_async(uint8_t *p, uint32_t n) {
    if (!radio_connected()) return -1;
    return bbc_write_async(&radio_video, p, n, video_send_window(), 1500);
}

static int stream_send(uint8_t *p, uint32_t n) {
    uint32_t off = 0;
    while (off < n && radio_connected()) {
        int w = bbc_write_slice(&radio_video, p + off, n - off, 1500);
        if (w <= 0) break;
        off += (uint32_t)w;
    }
    return off ? (int)off : -1;
}

static void *send_thread(void *arg) {
    (void)arg;
    uint32_t last_check = 0;
    // Debug: KA_DUMP=file writes the first KA_DUMP_KB (default 8192) KiB of what goes on
    // the radio, slices in order, as an Annex-B stream. It adds a write to each send.
    int dump_fd = -1;
    uint32_t dump_left = 0;
    if (env_str("KA_DUMP")) {
        dump_fd = open(env_str("KA_DUMP"), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        dump_left = (uint32_t)env_int("KA_DUMP_KB", 8192) * 1024u;
    }
    int drop_seq = -1;   // Ring Cap's backstop: this picture goes whole
    uint64_t last_chip_us = 0, last_stale_log_us = 0;
    for (;;) {
        uint32_t n;
        uint64_t t_got, qr_opp_us = 0;
        int qr_chip = -2;
        uint8_t *p = ring_get(&n, &t_got, &qr_opp_us, &qr_chip, 1000);
        if (!p) continue;
        uint8_t *h = p + 4;
        uint32_t len;
        memcpy(&len, h + 4, 4);
        // Extras length from header byte 31, as the read thread
        // decided it (run114): 12, or 20 with the echo TLV. Any
        // other value is corruption - drop the packet loud
        // rather than send a mis-framed slice.
        const int ext = h[KA_H_EXT_LEN];
        if (ext != KA_EXT_LEN && ext != KA_EXT_LEN_ECHO) {
            static volatile unsigned bad_ext_drops;
            unsigned n = __atomic_add_fetch(&bad_ext_drops, 1,
                                            __ATOMIC_RELAXED);
            static uint64_t last_bad_ext_log;
            uint64_t now_us = mono_us();
            if (now_us - last_bad_ext_log >= 1000000) {
                last_bad_ext_log = now_us;
                printf("video: packet extras length %d invalid (12/20), "
                       "dropped (%u total)\n", ext, n);
            }
            ring_release();
            continue;
        }

        // Ring Cap's backstop (video/ringcap.h): a head slice over 25 ms
        // old drops its whole picture by sequence number, the slices of it
        // still queued and any that arrive after (the ring is FIFO and a
        // picture's slices are contiguous, so the mark clears at the next
        // picture). Keyframes are exempt: one re-syncs every strip's
        // decoder, and dropping it costs more than its staleness. Cap off,
        // none of this runs and nothing is dropped.
        int cap = ring_cap_ms;
        if (cap > 0) {
            uint16_t pic;
            memcpy(&pic, h + KA_H_PIC, 2);
            uint64_t now_us = mono_us();
            uint64_t age = now_us > t_got ? now_us - t_got : 0;
            if ((int)pic == drop_seq) {
                __atomic_add_fetch(&ringcap_stale_slices, 1, __ATOMIC_RELAXED);
                ring_release();
                continue;
            }
            drop_seq = -1;
            if (h[KA_H_TYPE] != 1 && ringcap_stale(cap, age)) {
                drop_seq = pic;
                // Byte Cap grid evidence: a bound picture Ring
                // Cap stale-dropped anyway is redundant where
                // it matters (counted once, at the head slice).
                if (byte_cap_profile) tstat_bytecap_dropped(pic);
                __atomic_add_fetch(&ringcap_stale_pics, 1, __ATOMIC_RELAXED);
                __atomic_add_fetch(&ringcap_stale_slices, 1, __ATOMIC_RELAXED);
                if (now_us - last_stale_log_us >= 1000000) {
                    last_stale_log_us = now_us;
                    printf("video: ring cap: picture %u dropped whole, head %.1f ms old, depth %d\n",
                           pic, age / 1000.0, ring_count());
                }
                ring_release();
                continue;
            }
        }
        // The 5 s lines' ring sample: depth behind this slice, its head
        // age, and the chip queue where a fresh sample exists. Always, cap
        // on or off: the off flight is what sizes the queue.
        {
            uint64_t now_us = mono_us();
            // Chip sample freshness: 50 ms while the cap polls
            // it every 4 ms; cap off it rides the backlog
            // check after the write (~50 ms cadence, already paid for),
            // so logging accepts 150 ms there (run 44: the
            // off flight's chip/eff-age verdict was blind).
            const uint64_t fresh_us = cap > 0 ? 50000 : 150000;
            int chip = chip_sample_us && now_us - chip_sample_us < fresh_us
                           ? chip_bytes : -1;
            const uint64_t head_age = now_us > t_got ? now_us - t_got : 0;
            int64_t eff_age = -1, chip_age = -1;
            if (chip >= 0) {
                chip_age = (int64_t)ringcap_chip_age_us(
                    chip, radio_tgt_bitrate(), fps > 0 ? fps : venc_fps);
                eff_age = (int64_t)ringcap_eff_age_us(
                    (int64_t)head_age, (uint64_t)chip_age);
            }
            tstat_ring_sample(ring_count(), head_age, chip,
                              eff_age, chip_age);
        }

        // Ours: how long this slice waited here, the last write's time, the backlog.
        static uint64_t last_write_us;
        if (lat_info()) {
            uint64_t t_now = mono_us();
            ka_put_t10(h + KA_H_T_QUEUE, t_now > t_got ? (t_now - t_got) / 10 : 0);
            ka_put_t10(h + KA_H_T_WRITE, last_write_us / 10);
            int depth = ring_count();
            h[KA_H_DEPTH] = (uint8_t)(depth > 255 ? 255 : depth);
        }

        // Stock's framing: the byte count since link-up, the checksum, the trailer.
        uint32_t total = len + 50 + (uint32_t)ext;
        radio_total_video_send += total;
        uint32_t t = radio_total_video_send;
        uint8_t *e = p + HDR;
        for (int o = 0; o < ext; o += e[o]) {
            if (e[o] == 0) {
                e[o] = 6; e[o + 1] = KA_EXT_TOTAL;
                memcpy(e + o + 2, &t, 4);
                break;
            }
        }
        p[0] = 0; p[1] = 0; p[2] = 0; p[3] = 1;
        h[KA_H_MAGIC] = 0x80;
        h[KA_H_SUM] = ka_hdr_sum(h);
        uint8_t *tr = p + HDR + ext + len;
        tr[0] = 0xee; tr[1] = 0x29; tr[2] = 0x55; tr[3] = 0x9f;
        uint64_t t_start = mono_us();
        int sent = video_send_window() > 1 ? stream_send_async(p, total) : stream_send(p, total);
        last_write_us = mono_us() - t_start;
        if (sent != (int)total) shared.vsend_fail++;
        if (dump_fd >= 0 && sent == (int)total && dump_left >= len) {
            if (write(dump_fd, p + HDR + ext, len) == (ssize_t)len) dump_left -= len;
            else dump_left = 0;
            if (!dump_left) { close(dump_fd); dump_fd = -1; puts("video: KA_DUMP full"); }
        }
        uint64_t pts;
        memcpy(&pts, h + 18, 8);
        const uint64_t t_end = mono_us();
        const int strip = (h[KA_H_SLICE] & KA_SLICE_STRIP)
                              ? (h[KA_H_SLICE] & KA_SLICE_INDEX) : -1;
        uint16_t pic_seq;
        memcpy(&pic_seq, h + KA_H_PIC, 2);
        tstat_add(pts, t_got, t_start, t_end, (h[KA_H_SLICE] & KA_SLICE_LAST) != 0,
                  strip, pic_seq);
        // Queue Reorder shadow: strip 0's measured queue time beside
        // the opportunity bound taken at its put (qr_chip -2: no
        // snapshot was taken - OFF, or not strip 0). A stale-dropped
        // strip 0 never reaches here; the line's queue n beside pics
        // shows that gap.
        if (strip == 0 && qr_chip != -2)
            tstat_qreorder_queue(qr_opp_us, t_start > t_got ? t_start - t_got : 0);
        // Byte Cap grid evidence: strip 0's measured queue
        // time, joined by seq to its put snapshot (profile on
        // only; the grid itself actuates nothing).
        if (byte_cap_profile && strip == 0)
            tstat_bytecap_queue(pic_seq, t_start > t_got ? t_start - t_got : 0);
        // Packet-length counters (run 68, always on): this
        // packet's total bytes against the chip's 10,213-byte
        // write cliff, and the write time by write count.
        if (strip >= 0 && sent == (int)total)
            tstat_pktsize(strip, (int)total, t_end > t_start ? t_end - t_start : 0);
        // TDD phase buckets (run 64, log-only): this strip's
        // ready phase (encoder-out t_got on the radio clock,
        // relative to window-open) against its queue+write.
        // Frame clock only - no coarse fallback, and
        // frameclock_ap_us is mutex-guarded where ap_at's
        // ap_track statics are read-thread only. A reframe
        // between t_got and here can misbucket one slice;
        // the stats window resets on a period change.
        if (strip >= 0) {
            double period = 0, phi = 0; unsigned gen = 0;
            uint64_t ap = 0;
            const double vlen = frameclock_video_len_us();
            if (frameclock_frame(&period, &phi, &gen) == 0 &&
                frameclock_ap_us(t_got, &ap) == 0)
                tstat_tdd(strip, tdd_phase_open_us(ap, period, phi, vlen),
                          period, vlen,
                          t_start > t_got ? t_start - t_got : 0,
                          t_end > t_start ? t_end - t_start : 0);
            else
                tstat_tdd(strip, -1, 0, 0, 0, 0);
        }
        // The packet is the ring's again from here: what is still
        // wanted of its header first.
        const uint8_t slice_flags = h[KA_H_SLICE], pic_fps = h[KA_H_FPS];
        ring_release();

        // What the radio still has queued, asked with this slice out and
        // not in hand (video/chipsample.h): a round trip the slice, and
        // everything behind it, used to wait for. Two askers: Ring Cap's
        // age sum, and the backlog check that trims the rate, once in 50 ms
        // after a picture's last slice. Both let a waiting slice go first.
        // One answer does for both.
        const uint32_t now = raw_ms();
        const int check_backlog =
            cfg_get("video_strategy", 0) != 2 && (fc_bitmap & 1) &&
            backlog_due(ring_count(), now - last_check) &&
            (slice_flags & (KA_SLICE_MORE | KA_SLICE_LAST)) != KA_SLICE_MORE;
        const uint64_t ask_us = mono_us();
        if (!radio_connected() ||
            !(check_backlog || chipsample_due(cap, ring_count(), ask_us - last_chip_us)))
            continue;
        last_chip_us = ask_us;
        int left = chipsample_ahead(radio_ringbuf_left(), sent);
        if (left >= 0) {
            chip_bytes = left;
            chip_sample_us = ask_us;
        }
        if (!check_backlog) continue;
        last_check = now;
        if (left < 0) continue;
        // The radio's own backlog on port 3 trims the rate.
        if (radio_relay_mode() && radio_relay_bb_left() > left) left = radio_relay_bb_left();
        int tgt = radio_tgt_bitrate();
        int lim = (int)((tgt / 8.0) * 1024.0 / 60.0);
        if (radio_mcs() <= 0) lim = lim * 16 / 10;
        else if (pic_fps <= 60) lim = lim * 15 / 10;
        if (left > lim) {
            if (video_verbose) printf("video: bitrate down, radio queue limit %d, queued %d\n", lim, left);
            set_venc_bitrate(0, (int)(venc_kbps * 0.8), 5);
            // Stock's pause for the radio to drain: not with a slice waiting.
            if (!ring_count()) usleep(2000);
        }
    }
    return NULL;
}

// Pause the encoder's input while its output or
// the send path is backed up. The 6-picture backlog is the CV610's: on the
// AR9311 left_frames is the pictures in the encoder, at most its 5 camera
// buffers (backends/ar9311/encoder.c), so only `busy` pauses it there - a full
// encoder already holds every camera buffer and capture waits for one back.
static void *drop_thread(void *arg) {
    (void)arg;
    for (;;) {
        while (!venc_running) usleep(10000);
        int enabled = 1;
        while (venc_running) {
            pthread_mutex_lock(&venc_mtx);
            if (venc_running) {
                if (left_frames >= 6 || __atomic_load_n(&busy, __ATOMIC_RELAXED)) {
                    if (enabled) venc_input_enable(0);
                    enabled = 0;
                } else if (!enabled) {
                    venc_input_enable(1);
                    enabled = 1;
                }
            }
            pthread_mutex_unlock(&venc_mtx);
            usleep(10000);
        }
    }
    return NULL;
}

void video_link(int up) {
    // Every link edge invalidates the suppression cache's
    // generation (ground/lanes.h): state may lapse/restore across
    // a flap, so the next same-value re-assert must dispatch.
    // Both edges: an entry completed while down must not eat the
    // first re-assert on the new link either.
    ground_link_event();
    if (up) __atomic_and_fetch(&busy, ~4, __ATOMIC_RELAXED);
    else {
        __atomic_or_fetch(&busy, 4, __ATOMIC_RELAXED);
        // Ring Cap's pause does not outlive the link: the ring is flushed
        // and the channel recreated, and the read thread's next evaluation
        // resumes the state it holds.
        __atomic_and_fetch(&busy, ~BUSY_RING_CAP, __ATOMIC_RELAXED);
    }
    if (!up) link_fallback_restore("link loss");
    // Strips only for the ground that asked (KA_CMD_STRIPS): whatever ground
    // the link finds next asks again (video_strips_link).
    video_strips_link(up);
}

static void set_fifo(pthread_t t, int prio, const char *tag)
{
    struct sched_param sp;
    sp.sched_priority = prio;
    { const int r = pthread_setschedparam(t, SCHED_FIFO, &sp);
      if (r) printf("sched: %s: SCHED_FIFO %d refused (%s), keeping SCHED_OTHER\n",
                    tag, prio, strerror(r)); }
}

int video_start(void) {
    pthread_t t;
    if (ring_init()) return -1;
    tstat_start();
    if (pthread_create(&t, NULL, send_thread, NULL)) return -1;
    set_fifo(t, 30, "send");
    pthread_detach(t);
    if (pthread_create(&t, NULL, read_thread, NULL)) return -1;
    set_fifo(t, 40, "read");
    pthread_detach(t);
    if (pthread_create(&t, NULL, drop_thread, NULL)) return -1;
    /* drop_thread stays SCHED_OTHER: a 10 ms poll loop that must never
     * preempt the read/send threads above. */
    pthread_detach(t);
    return 0;
}

void video_stop(void) {
    video_send_stop();
}
