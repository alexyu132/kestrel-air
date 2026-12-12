// Ours: the camera locked to the ground's screen.
//
// Adopted from upstream gehee/kestrel-air bde1799 + e075f6e (the air-side
// loop; upstream has no ground sender - kestrel-gnd's is ours), adapted
// to this fork:
//   - KA_CMD_CAM_LOCK is 0x4b here (upstream 0x46 is our Early Strip;
//     0x49 Ring Cap and 0x4a Link Profile are taken).
//   - The actuator is the SC231AI's VBLANK through fpvOS's writable-
//     VBLANK driver, clamped in the loop and again in the actuator:
//     fastest nominal x 1.0135 (a driver-range fastest alone would let
//     the law make wild cadence excursions), slowest nominal
//     + 60 us a frame. NT99235 has no writable VBLANK: no lock there,
//     and camlock=1 is not advertised for it.
//   - Exactly one VTS owner: while a grid is held, genlock and N3 stand
//     down (camlock_active), as they already stand down for each other.
//   - Faults disable loudly: a refused write or a readback mismatch,
//     or no convergence (|median error| still over 1 ms 12 s after the
//     first write; the sim settles in 2.5-4.3 s), restores the nominal
//     frame length and latches off until the ground toggles it or
//     sends a materially different grid - the 2-3 s re-send of the same
//     grid must not revive a faulting loop every few seconds.
//
// The ground sends a grid on our own clock - a frame's length and one
// capture time on it - from the capture times the slices already carry,
// re-sent every few seconds and whenever it moves. Each capture's place
// on the grid is the error (camlock_capture, from the video thread); a
// thread of its own turns it into the sensor's frame rate, at most ten
// writes a second, so a slow sensor write never holds up the video. The
// sensor counts whole lines, so the rate asked sits where it changes
// from one line count to the next and the captures stay within some
// tens of us (sim; unproven until flown).
//
// Left alone, the camera's own rate is measured first (its capture
// stamps at its mode's rate): a sensor's frame is a little off the one
// asked of it. A lock asked for before that measure waits for it, a
// second or two after a new mode. Without a word for 30 s, or with the
// link gone, the camera goes back to its mode's own rate. With no grid
// ever sent (the HUD toggle's default OFF) nothing here writes the
// sensor: today's behaviour exactly.
#include "camera/camlock.h"
#include "camera/camlock_step.h"
#include "camera/pipeline.h"
#include "common/clock.h"
#include "radio/radio.h"

#include <pthread.h>
#include <stdio.h>
#include <unistd.h>

#define CAMLOCK_TIMEOUT_MS 30000
#define CAMLOCK_SETTLE     8        // captures after a rate change that are not yet at the new rate
#define CAMLOCK_CONVERGE_MS 12000   // first write to |median error| < 1 ms, else fault

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static int want, running, nominal_fps = 60;
static int restarted;               // a new pipeline: the sensor is at its mode's rate again
static double period_us;            // a frame of the grid
static uint64_t anchor;             // a capture time on it, our clock
static uint64_t heard_ms, last_pts;
static camlock_filter filt;
static int fresh;
static int faulted;
static int reacquire;               // grid moved materially: settle/converge clocks restart
static int applied_vblank = -1;     // last VBLANK written, for the log
// The camera's own rate: its captures while it runs its mode's rate.
static int at_nominal = 1, settle = CAMLOCK_SETTLE;
static uint64_t free_pts[CAMLOCK_FREE_N];
static int free_n;
static double scale = 1;            // its real frame over the one asked
static int scale_ok;

int camlock_active(void) {
    pthread_mutex_lock(&mtx);
    int a = want && !faulted;
    pthread_mutex_unlock(&mtx);
    return a;
}

int camlock_vblank(void) {
    pthread_mutex_lock(&mtx);
    int v = applied_vblank;
    pthread_mutex_unlock(&mtx);
    return v;
}

void camlock_capture(uint64_t pts_us) {
    pthread_mutex_lock(&mtx);
    last_pts = pts_us;
    if (want && !faulted && period_us > 0) {
        camlock_filter_add(&filt, camlock_phase(pts_us, anchor, period_us));
        fresh = 1;
    }
    if (at_nominal && !scale_ok) {
        if (settle > 0) {
            settle--;
        } else {
            if (free_n < CAMLOCK_FREE_N) free_pts[free_n++] = pts_us;
            const double p = free_n >= CAMLOCK_FREE_MIN ? camlock_free_period(free_pts, free_n) : 0;
            if (p > 0) {
                scale = camlock_scale(p, nominal_fps);
                scale_ok = 1;
                printf("camlock: the camera's own frame %.3f us (%.3f fps for %d asked)\n", p, 1e6 / p, nominal_fps);
            } else if (free_n == CAMLOCK_FREE_N) {
                free_n = 0;             // no rate in them (pictures lost): again
            }
        }
    }
    pthread_mutex_unlock(&mtx);
}

// The sensor is at its mode's rate again (or leaves it). Under mtx.
static void nominal_now(int yes) {
    if (yes && !at_nominal) {
        settle = CAMLOCK_SETTLE;
        free_n = 0;
    }
    at_nominal = yes;
}

// Restore the nominal frame length; 0 when written (or nothing to undo).
static int restore_nominal(int nominal) {
    int vb = -1;
    int rc = camera_set_frame_period_us(1e6 / nominal, nominal, &vb);
    pthread_mutex_lock(&mtx);
    if (rc == 0) applied_vblank = vb;
    nominal_now(1);
    pthread_mutex_unlock(&mtx);
    return rc;
}

static void *control_thread(void *arg) {
    (void)arg;
    double applied = nominal_fps, logged_err = 0;
    camlock_state st = { 0 };
    int locked = 0, refused = 0, settled = 0;
    uint64_t log_ms = 0, set_ms = 0, first_write_ms = 0, lock_start_ms = 0;
    for (;;) {
        usleep(20000);
        pthread_mutex_lock(&mtx);
        if (want && mono_ms() - heard_ms > CAMLOCK_TIMEOUT_MS) {
            puts("camlock: no word from the ground, the camera back at its own rate");
            want = 0;
        }
        if (want && !radio_connected()) {
            puts("camlock: the link went, the lock with it");
            want = 0;
        }
        if (reacquire) {
            reacquire = 0;
            settled = 0;
            first_write_ms = 0;
            st.integ = 0;
        }
        if (restarted) {            // a new pipeline runs its mode's rate
            restarted = 0;
            applied = nominal_fps;
            locked = 0;
            settled = 0;
            first_write_ms = 0;
            st.integ = 0;
        }
        const double T = period_us, sc = scale;
        const int nominal = nominal_fps;
        const double asked_max = camlock_fastest_fps_clamped(nominal);
        const int reach = camlock_in_reach(T, nominal, asked_max / sc);
        // Held at the last rate while the filter fills (the grid's frame
        // changed), and at the mode's until the camera's own rate is known:
        // back to the mode's rate only when the lock is off or faulted.
        const int active = want && reach && !faulted;
        const int on = active && scale_ok && filt.n >= 3;
        const int had = fresh;
        const double e = on && had ? camlock_filter_median(&filt) : 0;
        fresh = 0;
        if (want && !reach && !refused)
            printf("camlock: a frame every %.2f us (%.3f fps) is out of this mode's reach (%d fps, %.3f at most)\n",
                   T, 1e6 / T, nominal, asked_max / sc);
        refused = want && !reach;
        pthread_mutex_unlock(&mtx);

        if (!active) {
            if (locked || applied != nominal) {
                if (restore_nominal(nominal) == 0)
                    printf("camlock: off, %d fps, vblank %d readback %d\n", nominal,
                           camlock_vblank(), camera_vblank_readback());
                else
                    fprintf(stderr, "camlock: restoring %d fps refused\n", nominal);
                applied = nominal;
                locked = 0;
                settled = 0;
                first_write_ms = 0;
                st.integ = 0;
            }
            continue;
        }
        if (!on || !had || mono_ms() - set_ms < CAMLOCK_WRITE_MS) continue;
        const double fps = camlock_rate(&st, e, T, asked_max, sc);
        if (fabs(fps - applied) > 0.002) {
            int vb = -1;
            if (camera_set_frame_period_us(1e6 / fps, nominal, &vb) != 0) {
                fprintf(stderr, "camlock: FAULT sensor write refused or readback mismatch "
                                "(%.3f fps asked) - lock off, nominal restored\n", fps);
                pthread_mutex_lock(&mtx);
                faulted = 1;
                pthread_mutex_unlock(&mtx);
                restore_nominal(nominal);
                applied = nominal;
                locked = 0;
                settled = 0;
                first_write_ms = 0;
                st.integ = 0;
                continue;
            }
            applied = fps;
            if (!first_write_ms) {
                first_write_ms = mono_ms();
                lock_start_ms = first_write_ms;
            }
            pthread_mutex_lock(&mtx);
            applied_vblank = vb;
            nominal_now(0);
            pthread_mutex_unlock(&mtx);
        }
        set_ms = mono_ms();
        if (!locked) {
            printf("camlock: holding the camera on a frame of %.3f us: %.3f fps (%.3f at most)\n",
                   T, 1e6 / T, asked_max / sc);
            locked = 1;
        }
        if (!settled && first_write_ms && fabs(e) < 200) {
            settled = 1;
            // Run 47: readback beside intent - vblank is what the lock
            // last wrote, readback is the sensor's own report now.
            printf("camlock: settled in %.1f s (median error %+.0f us, vblank %d readback %d)\n",
                   (mono_ms() - lock_start_ms) / 1000.0, e, camlock_vblank(),
                   camera_vblank_readback());
        }
        // Divergence guard: a working loop is inside 1 ms long before
        // this (sim 2.5-4.3 s to 200 us). Still outside it 12 s after
        // the first write means the actuator is not moving the phase
        // as modelled - fault off rather than chase it all pack. The
        // ground's 15 s slack guard is the other half of this.
        if (!settled && first_write_ms &&
            mono_ms() - first_write_ms > CAMLOCK_CONVERGE_MS && fabs(e) > 1000) {
            fprintf(stderr, "camlock: FAULT no convergence (median error %+.0f us 12 s after "
                            "the first write) - lock off, nominal restored\n", e);
            pthread_mutex_lock(&mtx);
            faulted = 1;
            pthread_mutex_unlock(&mtx);
            restore_nominal(nominal);
            applied = nominal;
            locked = 0;
            first_write_ms = 0;
            st.integ = 0;
            continue;
        }
        const uint64_t t = mono_ms();
        if (t - log_ms >= 5000 || fabs(e - logged_err) > 1000) {
            const int vb = camlock_vblank(), rb = camera_vblank_readback();
            printf("camlock: captures %+.0f us from the grid, %.3f fps asked, vblank %d readback %d, %s\n",
                   e, applied, vb, rb, settled ? "settled" : "acquiring");
            // Log-only (run 47): a readback that does not stand at the
            // written value is the actuator not holding - named here,
            // faulting on it waits for bench distributions.
            if (vb >= 0 && rb >= 0 && rb != vb)
                fprintf(stderr, "camlock: WARNING vblank readback %d != written %d\n", rb, vb);
            log_ms = t;
            logged_err = e;
        }
    }
    return NULL;
}

void camlock_set(int enable, uint32_t period_q8, uint32_t anchor_low) {
    if (!camera_rate_settable()) return;
    pthread_mutex_lock(&mtx);
    heard_ms = mono_ms();
    const double p = period_q8 / 256.0;
    const int on = enable && p > 1000 && p < 50000;
    const uint64_t a = camlock_anchor(anchor_low, last_pts ? last_pts : mono_us());
    // How far the grid moved: the errors kept were against the old one.
    // Mostly some tens of us, as the ground follows its screen; a target
    // change (Slack Floor step, Commit Lead) moves it by that step.
    double moved = 0;
    if (want && on && period_us > 0) moved = camlock_phase(a, anchor, p);
    const int fresh_lock = on != want || fabs(p - period_us) > 0.5;
    const int said = fresh_lock || fabs(moved) > 200;
    if (fresh_lock) filt.n = filt.idx = 0;
    else camlock_filter_move(&filt, moved, p);
    // A fault latch clears on a toggle off, or a materially different
    // grid (a re-anchor after a mode/source change) - never on the
    // periodic re-send of the same grid.
    if (!on || fresh_lock || fabs(moved) > 1000) faulted = 0;
    if (on && (fresh_lock || fabs(moved) > 500)) reacquire = 1;
    want = on;
    period_us = on ? p : 0;
    anchor = a;
    if (!running && want) {
        pthread_t th;
        if (pthread_create(&th, NULL, control_thread, NULL) == 0) {
            pthread_detach(th);
            running = 1;
        }
    }
    pthread_mutex_unlock(&mtx);
    if (said) {
        if (on) printf("camlock: on, a frame every %.3f us, a capture at %llu us of ours\n", p, (unsigned long long)a);
        else puts("camlock: off");
    }
}

void camlock_nominal_fps(int fps) {
    pthread_mutex_lock(&mtx);
    nominal_fps = fps > 0 ? fps : 60;
    restarted = 1;
    filt.n = filt.idx = 0;
    fresh = 0;
    at_nominal = 1;                 // the new pipeline's own rate, to be measured
    settle = CAMLOCK_SETTLE;
    free_n = 0;
    scale = 1;
    scale_ok = 0;
    applied_vblank = -1;
    pthread_mutex_unlock(&mtx);
}
