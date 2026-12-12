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
#include "camera/camlock.h"
#include "video/internal.h"
#include "video/ring.h"
#include "video/ringcap.h"
#include "video/race.h"
#include "video/stats.h"
#include "camera/image.h"
#include "imu/imu.h"
#include "app/state.h"
#include "radio/frameclock.h"
#include "radio/n3.h"
#include "video/aptrack.h"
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
#define EXT KA_EXT_LEN
#define PKT_MAX 0x80000

int video_verbose;
int video_window = 1;   // --bb-window: unacknowledged video writes allowed (1 = stock)
volatile int video_stream_flag = -1;   // 1 got a packet, 0 a 50 ms wait came up empty

int width = 1920, height = 1080, fps = 100, src_fps = 100;   // fps: encoded, src_fps: sensor
pthread_mutex_t venc_mtx = PTHREAD_MUTEX_INITIALIZER;
volatile int venc_running, venc_kbps, venc_fps;
volatile int venc_recreate;      // ours: tune_poll asks the read loop for a new channel
volatile int venc_fallback_540;  // ours: the scaler 540p faulted (encoder.c recover)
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
volatile unsigned ringcap_pauses, ringcap_pause_ms;
volatile unsigned ringcap_stale_pics, ringcap_stale_slices;
volatile unsigned ringcap_dropped_capture;
volatile unsigned ringcap_venc_downs;   // cap-trip trims (run 44 verdict)
// The chip TX queue's bytes, sampled by the send thread: every 4 ms
// while the cap is on (it judges the age sum), and cap-off from the
// backlog check's existing ~50 ms round trip for the verdict lines
// (run 44), so off still costs no extra radio traffic.
static volatile int chip_bytes = -1;
static volatile uint64_t chip_sample_us;

// Race Mode (KA_CMD_RACE, video/race.h): the rung the ground's
// ladder holds, -1 off. Manual Ring Cap is stored apart and
// restored on race off/link loss; while race runs the effective cap
// is the rung's 8 ms. Focus QP is forced at R1/R2 by OR-ing into
// roi_update's want (ch0_focus_en itself is never written, so the
// manual Focus Mode restores itself). R0 does not force focus off:
// the pilot's Focus Mode stands there. Silence over 5 s falls to
// the R2-equivalent fail-safe (never R0, never full manual) until
// an explicit off, a fresh rung, or link loss.
static volatile int race_rung = -1;
static volatile int race_manual_ring_cap;
static volatile uint64_t race_last_refresh_ms;
static volatile int race_failsafe;
static race_guard race_guard_state;
static volatile int race_trim_permille = 1000;

static void ring_cap_apply(int ms) {
    if (ms != ring_cap_ms) {
        if (ms) printf("video: ring cap %d ms\n", ms);
        else puts("video: ring cap off");
    }
    ring_cap_ms = ms;
}
void video_set_ring_cap(int ms) {
    ms = ms <= 0 ? 0 : ms > 25 ? 25 : ms;
    race_manual_ring_cap = ms;
    if (race_rung >= 0) {
        printf("video: ring cap %d ms stored (Race Mode owns it until off)\n", ms);
        return;
    }
    ring_cap_apply(ms);
}
int video_ring_cap_ms(void) { return ring_cap_ms; }
int video_race_rung(void) { return race_rung; }
int video_race_trim(void) { return race_trim_permille; }
int video_race_focus(void) { return race_rung >= 1; }

static void race_restore(const char *why) {
    if (race_rung < 0) return;
    race_rung = -1;
    race_failsafe = 0;
    race_trim_permille = 1000;
    race_guard_state.trim_permille = 1000;
    ring_cap_apply(race_manual_ring_cap);
    radio_race_off();
    roi_update(1);
    printf("video: race mode off (%s) - manual ring cap %d ms, profile and share restored\n",
           why, race_manual_ring_cap);
}
void video_race_set(int rung) {
    if (rung == 0xff) { race_restore("ground off"); return; }
    if (rung < 0 || rung > 2) {
        printf("video: race rung %d refused (0/1/2, 0xff off)\n", rung);
        return;
    }
    race_last_refresh_ms = mono_ms();
    const int changed = rung != race_rung || race_failsafe;
    const int old_rung = race_rung;
    race_rung = rung;
    race_failsafe = 0;
    if (!changed) return;   // 1 Hz refresh: no re-apply, no log
    // Carry guard trim across up-steps (run 37, race.h).
    race_trim_permille = race_guard_carry_trim(old_rung, rung, race_trim_permille);
    race_guard_state.trim_permille = race_trim_permille;
    race_guard_state.last_step_ms = 0;
    ring_cap_apply(race_rungs[rung].ring_cap_ms);
    radio_race_rung(rung);
    roi_update(1);   // focus QP now, not at the next bitrate change
    printf("video: race R%d (share %d permille, resend cap %d/off %d, ring cap %d ms, focus %s)\n",
           rung, race_rungs[rung].share_permille, race_rungs[rung].retx_cap_frames,
           race_rungs[rung].retx_off_frames, race_rungs[rung].ring_cap_ms,
           race_rungs[rung].focus_qp ? "on" : "manual");
}
// Expiry + guard, from ring_cap_poll (the read thread, per slice;
// race forces Ring Cap 8 so the poll runs while race is on).
static void race_poll(int64_t head_age_us, int depth) {
    if (race_rung < 0) return;
    const uint64_t now = mono_ms();
    if (!race_failsafe && now - race_last_refresh_ms > 5000) {
        race_failsafe = 1;
        race_rung = 2;
        ring_cap_apply(race_rungs[2].ring_cap_ms);
        radio_race_rung(2);
        roi_update(1);
        puts("video: race refresh silent 5 s - R2 fail-safe until off/link loss");
    }
    int busy = 0, fresh = 0;
    radio_retx_snapshot(&busy, &fresh);
    const int trim = race_guard_eval(&race_guard_state, head_age_us, depth,
                                     busy, fresh, now);
    if (trim != race_trim_permille) {
        race_trim_permille = trim;
        printf("video: race guard trim %d permille (head %.1f ms, depth %d, retx busy %d)\n",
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
    if (!cap && !ringcap.paused) return;   // off, and holding nothing: today
    uint64_t now = mono_us();
    uint64_t head_t = 0;
    int64_t head_age = ring_head_t_got(&head_t) && now > head_t
                           ? (int64_t)(now - head_t) : -1;
    race_poll(head_age, ring_count());
    int chip = chip_bytes;
    uint64_t chip_age = chip >= 0 && now - chip_sample_us < 50000
                            ? ringcap_chip_age_us(chip, radio_tgt_bitrate(), fps) : 0;
    int act = ringcap_eval(&ringcap, cap, head_age, ring_count(), chip_age, now);
    if (!act) return;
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
        if (act & RINGCAP_VENC_DOWN) {
            __atomic_add_fetch(&ringcap_venc_downs, 1, __ATOMIC_RELAXED);
            venc_down(6);
        }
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
    int n = ring_count();
    if (n >= 16) {
        __atomic_or_fetch(&busy, 2, __ATOMIC_RELAXED);
    } else if (n >= 10) {
        if (!(fc_bitmap & 8)) return;
        if (cnt5 == 0) {
            if (video_verbose) printf("video: bitrate down, %d pictures queued in the encoder\n", n);
            venc_down(1);
        }
        cnt5 = (cnt5 + 1) % 5;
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
            if (c > 3) { c = 0; venc_down(1); }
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
#ifdef KA_PLATFORM_AR9311
            // The scaler 960x540@60 faulted while streaming - no frames
            // from it, or a second fault in a minute (encoder.c recover):
            // fall back to 1080p60 once, here where its next channel
            // would be made, instead of remaking the 540p channel until
            // the fault count ends the process. Outside venc_mtx: the
            // fallback reloads the camera drivers, and nothing in it
            // takes the lock.
            if (venc_fallback_540) {
                venc_fallback_540 = 0;
                // Unless the ground has already asked for another mode
                // since the fault: that ask is the newer word.
                if (width == 960 && height == 540) {
                    app_fallback_1080("no frames, or repeated faults");
                    roi_cache[0] = -1;
                    continue;
                }
            }
#endif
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
#ifdef KA_PLATFORM_AR9311
            } else if (width == 960 && height == 540) {
                // The channel would not be made or started in the native
                // 540p mode (capture dimensions, an encoder format, STREAMON):
                // fall back to 1080p60 once - the next channel this loop
                // makes is in it - rather than retrying 540p forever.
                app_fallback_1080("encoder channel");
                roi_cache[0] = -1;
#endif
            } else {
                usleep(100000);   // refused (a bad tune value?): not a busy loop
            }
            cnt = 0;
            first = 1;
            stash_len = 0;
            slice_idx = 0;        // ours: the new channel starts a new picture
            p_bytes = 0;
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
            if (cnt == 1 || cnt > (first ? 20 : 48)) {
                if (radio_retx_too_many()) {
                    int nk = (int)((double)cur - (double)want * 0.1);
                    if (nk >= want / 2) set_venc_bitrate(0, nk, 3);
                } else {
                    set_venc_bitrate(0, cur + 512 < want ? cur + 512 : want, 3);
                }
                cnt = 1;
            }
        } else if (want < cur) {
            set_venc_bitrate(0, (int)(radio_tgt_bitrate() * 0.7), 4);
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
        uint8_t *payload = pkt + HDR + EXT;
        // While Ring Cap holds the input paused, wake often to re-evaluate
        // the resume: at the usual 50 ms the ring could sit drained with
        // the encoder still stopped. Unpaused (and always, cap off) the
        // wait is today's 50 ms.
        int r = stream_get(payload + stash_len, PKT_MAX - HDR - EXT - 4 - stash_len, &f,
                           ringcap.paused ? 2 : 50);
        uint64_t t_got = mono_us();
        if (r < 1) {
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
        if (slice_idx == 0) {
            seq++;
            // Camera lock's phase sample: this picture's capture time.
            // A no-op while no grid is held (the default).
            camlock_capture(f.pts);
        }

        // Ours: after the picture's last slice, the IMU samples as SEI NAL
        // units. plen is what goes on the radio; len stays the video's own.
        uint32_t plen = len;
        if (f.frame_end && imu_dev && len + 512 < PKT_MAX - HDR - EXT - 4)
            plen += imu_sei(payload + len, PKT_MAX - HDR - EXT - 4 - len, f.pts, seq);

        uint32_t now = raw_ms();
        uint8_t *h = pkt + 4;
        memset(pkt, 0, HDR + EXT);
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
        h[KA_H_EXT_LEN] = EXT;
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
                    frameclock_n3_note_phase(ap, period, gen);
                }
            }
            h[KA_H_TAG] = KA_TAG;    // the version message is only sent in some states: say it here too
            h[KA_H_PROTO] = KA_PROTOCOL;
            h[KA_H_FEAT] = video_features();
        }
        uint32_t x = ka_xor32(payload, plen);
        uint8_t *e = pkt + HDR;
        e[0] = 6; e[1] = KA_EXT_XOR;
        memcpy(e + 2, &x, 4);
        ring_put(pkt, HDR + EXT + plen + 4, t_got);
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
                if (p_bytes > lim) {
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
static int stream_send_async(uint8_t *p, uint32_t n) {
    if (!radio_connected()) return -1;
    return bbc_write_async(&radio_video, p, n, video_send_window(), 1500) == 0 ? (int)n : -1;
}

static int stream_send(uint8_t *p, uint32_t n) {
    uint32_t off = 0;
    while (off < n) {
        if (!radio_connected()) return -1;
        int w = bbc_write(&radio_video, p + off, n - off, 1500);
        if (w <= 0) return -1;
        off += (uint32_t)w;
    }
    return (int)n;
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
        uint64_t t_got;
        uint8_t *p = ring_get(&n, &t_got, 1000);
        if (!p) continue;
        uint8_t *h = p + 4;
        uint32_t len;
        memcpy(&len, h + 4, 4);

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
            // The chip queue's bytes for the read thread's age sum, at most
            // every 4 ms (a radio round trip), only while the cap is on.
            if (radio_connected() && now_us - last_chip_us >= 4000) {
                last_chip_us = now_us;
                int left = radio_ringbuf_left();
                if (left >= 0) {
                    chip_bytes = left;
                    chip_sample_us = last_chip_us;
                }
            }
        }
        // The 5 s lines' ring sample: depth behind this slice, its head
        // age, and the chip queue where a fresh sample exists. Always, cap
        // on or off: the off flight is what sizes the queue.
        {
            uint64_t now_us = mono_us();
            // Chip sample freshness: 50 ms while the cap polls
            // it every 4 ms; cap off it rides the backlog
            // check below (~50 ms cadence, already paid for),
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

        // The radio's own backlog on port 3 trims the rate.
        uint32_t now = raw_ms();
        if (cfg_get("video_strategy", 0) != 2 && radio_connected() && (fc_bitmap & 1) &&
            now - last_check > 0x31 && (h[KA_H_SLICE] & (KA_SLICE_MORE | KA_SLICE_LAST)) != KA_SLICE_MORE) {
            last_check = now;
            int left = radio_ringbuf_left();
            if (left >= 0) {
                // Verdict sample (run 44): this round trip is
                // already paid; keep the local chip queue for
                // the 5 s lines even with Ring Cap off (the
                // cap-on 4 ms sampler above overwrites it).
                if (cap <= 0) {
                    chip_bytes = left;
                    chip_sample_us = mono_us();
                }
                if (radio_relay_mode() && radio_relay_bb_left() > left) left = radio_relay_bb_left();
                int tgt = radio_tgt_bitrate();
                int lim = (int)((tgt / 8.0) * 1024.0 / 60.0);
                if (radio_mcs() <= 0) lim = lim * 16 / 10;
                else if (h[KA_H_FPS] <= 60) lim = lim * 15 / 10;
                if (left > lim) {
                    if (video_verbose) printf("video: bitrate down, radio queue limit %d, queued %d\n", lim, left);
                    set_venc_bitrate(0, (int)(venc_kbps * 0.8), 5);
                    usleep(2000);
                }
            }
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
        uint32_t total = len + 50 + EXT;
        radio_total_video_send += total;
        uint32_t t = radio_total_video_send;
        uint8_t *e = p + HDR;
        for (int o = 0; o < EXT; o += e[o]) {
            if (e[o] == 0) {
                e[o] = 6; e[o + 1] = KA_EXT_TOTAL;
                memcpy(e + o + 2, &t, 4);
                break;
            }
        }
        p[0] = 0; p[1] = 0; p[2] = 0; p[3] = 1;
        h[KA_H_MAGIC] = 0x80;
        h[KA_H_SUM] = ka_hdr_sum(h);
        uint8_t *tr = p + HDR + EXT + len;
        tr[0] = 0xee; tr[1] = 0x29; tr[2] = 0x55; tr[3] = 0x9f;
        uint64_t t_start = mono_us();
        int sent = video_send_window() > 1 ? stream_send_async(p, total) : stream_send(p, total);
        last_write_us = mono_us() - t_start;
        if (sent != (int)total) shared.vsend_fail++;
        if (dump_fd >= 0 && sent == (int)total && dump_left >= len) {
            if (write(dump_fd, p + HDR + EXT, len) == (ssize_t)len) dump_left -= len;
            else dump_left = 0;
            if (!dump_left) { close(dump_fd); dump_fd = -1; puts("video: KA_DUMP full"); }
        }
        uint64_t pts;
        memcpy(&pts, h + 18, 8);
        tstat_add(pts, t_got, t_start, mono_us(), (h[KA_H_SLICE] & KA_SLICE_LAST) != 0,
                  (h[KA_H_SLICE] & KA_SLICE_STRIP) ? (h[KA_H_SLICE] & KA_SLICE_INDEX) : -1);
        ring_release();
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
    if (up) __atomic_and_fetch(&busy, ~4, __ATOMIC_RELAXED);
    else {
        __atomic_or_fetch(&busy, 4, __ATOMIC_RELAXED);
        // Ring Cap's pause does not outlive the link: the ring is flushed
        // and the channel recreated, and the read thread's next evaluation
        // resumes the state it holds.
        __atomic_and_fetch(&busy, ~BUSY_RING_CAP, __ATOMIC_RELAXED);
    }
    if (!up) race_restore("link loss");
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
