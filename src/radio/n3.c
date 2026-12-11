/* N3 loop (air side). Design: DESIGN.md section 4 (n3-radio-slot-phase).
 * Mirrors radio/genlock.c: 10 Hz, deadband, slew-limited trim, dithered
 * onto whole lines, restore the base VBLANK + zero the trim on disengage,
 * self-disable if VBLANK writes are refused. See radio/n3.h for the
 * ownership rule with genlock (exactly one loop drives the camera VTS).
 */
#include "radio/n3.h"

#include "common/clock.h"
#include "radio/frameclock.h"
#include "radio/genlock.h"
#include "camera/camlock.h"
#include "radio/n3_math.h"
#include "video/video.h"
#ifdef KA_PLATFORM_AR9311
#include "backends/ar9311/camera.h"
#endif
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#define N3_TICK_US 100000u           /* 10 Hz, as genlock */
#define N3_MIN_SAMPLES 10            /* pictures in the median before trimming */
#define N3_RAIL_LATCH_US 60000000u  /* trim at the rail this long: disable */
#define N3_RING 64                   /* per-picture phases kept (~1 s) */

static pthread_mutex_t n3_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_t n3_th;
static int n3_started, n3_enabled;
static double n3_ring[N3_RING];
static unsigned n3_ring_gen[N3_RING];
static int n3_ring_head, n3_ring_n;
static double n3_ring_period_us;
static double n3_trim, n3_acc;
static int n3_base_vblank = -1, n3_applied, n3_failed;
static uint64_t n3_rail_since;
static int n3_stood_down;   /* logged the stand-down once */

void frameclock_n3_note_phase(uint64_t ap_us, double period_us, unsigned gen) {
    if (period_us <= 0) return;
    pthread_mutex_lock(&n3_mtx);
    if (n3_ring_period_us && n3_ring_period_us != period_us) n3_ring_n = 0;
    n3_ring_period_us = period_us;
    n3_ring[n3_ring_head] = fmod((double)ap_us, period_us);
    n3_ring_gen[n3_ring_head] = gen;
    n3_ring_head = (n3_ring_head + 1) % N3_RING;
    if (n3_ring_n < N3_RING) n3_ring_n++;
    pthread_mutex_unlock(&n3_mtx);
}

int frameclock_n3_enabled(void) {
    pthread_mutex_lock(&n3_mtx);
    int e = n3_enabled;
    pthread_mutex_unlock(&n3_mtx);
    return e;
}

static void *n3_thread(void *arg) {
    (void)arg;
#ifdef KA_PLATFORM_AR9311
    uint64_t last_log = 0;
#endif
    for (;;) {
        usleep(N3_TICK_US);
        pthread_mutex_lock(&n3_mtx);
        int enabled = n3_enabled;
        double trim = n3_trim, acc = n3_acc;
        double ring[N3_RING];
        unsigned rgen[N3_RING];
        int rn = n3_ring_n, head = n3_ring_head;
        for (int i = 0; i < rn; i++) {
            int at = (head - rn + i + 2 * N3_RING) % N3_RING;
            ring[i] = n3_ring[at];
            rgen[i] = n3_ring_gen[at];
        }
        pthread_mutex_unlock(&n3_mtx);

        uint64_t now = mono_us();
        /* Disengaged: restore the base VBLANK once, then idle. Never
         * restore it while genlock is driving - it owns the actuator
         * then, and this loop has no trim applied while it stands down
         * (see below), so there is nothing of ours to restore. */
        if (!enabled) {
            if ((n3_applied || n3_base_vblank >= 0) && !frameclock_genlock_driving() &&
                !camlock_active()) {
                if (n3_base_vblank >= 0 && n3_applied) {
#ifdef KA_PLATFORM_AR9311
                    ar9311_sensor_set_vblank(n3_base_vblank);
#endif
                }
                pthread_mutex_lock(&n3_mtx);
                n3_trim = n3_acc = 0;
                pthread_mutex_unlock(&n3_mtx);
                n3_applied = 0;
                n3_rail_since = 0;
            }
            continue;
        }
#ifdef KA_PLATFORM_AR9311
        /* Genlock owns the knob while it drives: stand down without
         * touching VBLANK (no base to learn, no trim to apply). The
         * ground stops sending genlock errors while N3 is on, so this
         * lasts at most genlock's 5 s timeout after a handover. */
        if (frameclock_genlock_driving() || camlock_active()) {
            if (!n3_stood_down) {
                printf("n3: standing down, %s is driving the camera VTS\n",
                       camlock_active() ? "camera lock" : "genlock");
                n3_stood_down = 1;
            }
            continue;
        }
        n3_stood_down = 0;
        /* A frame change (re-form, width/mode): the samples are from the
         * old grid - clear them and hold the trim until the new grid has
         * enough pictures. The median below only uses this generation's. */
        double fperiod = 0, phi = 0, vlen = 0;
        unsigned fgen = 0;
        if (frameclock_frame(&fperiod, &phi, &fgen) != 0) continue;  /* no frame clock: hold */
        vlen = frameclock_video_len_us();
        if (vlen <= 0) continue;  /* video length not measured yet: hold */
        uint32_t line_ps, rows, exp;
        if (ar9311_sensor_timing(&line_ps, &rows, &exp)) continue;
        /* Strips only: in whole-picture mode the gating strip changes
         * meaning (the picture's last slice, not strip 3), and the loop
         * disengages - restore the base, zero the trim, idle until the
         * strips return. The enable latches, so it resumes on its own. */
        int strips_now = 1, strips_max = 1;
        video_strips(&strips_now, &strips_max);
        if (strips_now < 2) {
            if (n3_applied && n3_base_vblank >= 0) {
                ar9311_sensor_set_vblank(n3_base_vblank);
                pthread_mutex_lock(&n3_mtx);
                n3_trim = n3_acc = 0;
                pthread_mutex_unlock(&n3_mtx);
                n3_applied = 0;
            }
            continue;
        }
        /* Learn the base only once genlock has no trim applied: learning
         * it off genlock's applied trim would leave this loop's base a
         * line out and its trim railed compensating for it. */
        if (n3_base_vblank < 0) {
            if (frameclock_genlock_applied() != 0) continue;
            n3_base_vblank = ar9311_sensor_vblank();
            if (n3_base_vblank < 0) continue;
        }
        double line_us = (double)line_ps / 1e6;
        if (line_us <= 0) continue;

        /* This generation's samples only (a re-frame clears the ring's
         * meaning; the note function restarts it on a period change). */
        double samples[N3_RING];
        int ns = 0;
        for (int i = 0; i < rn; i++)
            if (rgen[i] == fgen) samples[ns++] = ring[i];
        if (ns < N3_MIN_SAMPLES) continue;
        double med = n3_circ_median(samples, ns, fperiod);
        double target = n3_target_phase(phi, vlen, fperiod);
        double err = n3_wrap(target - med, fperiod);

        if (err > N3_DEADBAND_US || err < -N3_DEADBAND_US) {
            /* Sign: err > 0 means strip-out is early, so the camera must
             * run slower to land later: a longer frame, a larger VBLANK,
             * a larger trim. The step has the same sign as err - the
             * opposite of genlock's, whose error is + = camera late
             * (see radio/n3_math.h). */
            double step = n3_step(err, line_us,
                                  N3_SLEW_LINES_PER_S * (double)N3_TICK_US / 1e6);
            trim += step;
            if (trim > N3_TRIM_MAX_LINES) trim = N3_TRIM_MAX_LINES;
            if (trim < -N3_TRIM_MAX_LINES) trim = -N3_TRIM_MAX_LINES;
        }
        /* Railed at +/-1 line for a minute: the loop is fighting a
         * non-phase error (wrong period, wrong video length, or the
         * incommensurability itself) - latch off and log, as a refused
         * VBLANK write does. The ground can re-enable it. */
        if (trim >= N3_TRIM_MAX_LINES - 1e-9 || trim <= -N3_TRIM_MAX_LINES + 1e-9) {
            if (!n3_rail_since) n3_rail_since = now;
            else if (now - n3_rail_since > N3_RAIL_LATCH_US) {
                printf("n3: trim railed at %+.1f lines for 60 s, disabling\n", trim);
                pthread_mutex_lock(&n3_mtx);
                n3_enabled = 0;
                pthread_mutex_unlock(&n3_mtx);
                n3_rail_since = 0;
                continue;
            }
        } else {
            n3_rail_since = 0;
        }
        acc += trim;
        int apply = 0;
        if (acc >= 1.0) { apply = 1; acc -= 1.0; }
        else if (acc <= -1.0) { apply = -1; acc += 1.0; }
        if (apply != n3_applied) {
            if (ar9311_sensor_set_vblank(n3_base_vblank + apply)) {
                if (!n3_failed) {
                    fprintf(stderr, "n3: VBLANK write refused, disabling\n");
                    n3_failed = 1;
                }
                pthread_mutex_lock(&n3_mtx);
                n3_enabled = 0;
                pthread_mutex_unlock(&n3_mtx);
                continue;
            }
            n3_applied = apply;
        }
        pthread_mutex_lock(&n3_mtx);
        n3_trim = trim; n3_acc = acc;
        pthread_mutex_unlock(&n3_mtx);
        if (now - last_log > 1000000u) {
            last_log = now;
            printf("n3: phase med %.2f ms target %.2f ms err %+d us trim %.3f lines vblank %d (base %d) period %.2f ms\n",
                   med / 1000.0, target / 1000.0, (int)err, trim, n3_base_vblank + n3_applied,
                   n3_base_vblank, fperiod / 1000.0);
        }
#else
        (void)enabled; (void)trim; (void)acc; (void)ring; (void)rgen; (void)rn;
#endif
    }
    return NULL;
}

void frameclock_n3_enable(int on) {
    pthread_mutex_lock(&n3_mtx);
    n3_enabled = on ? 1 : 0;
    if (on && !n3_started) {
        n3_started = 1;
        if (pthread_create(&n3_th, NULL, n3_thread, NULL)) {
            n3_started = 0;
            fprintf(stderr, "n3: thread start failed\n");
        } else {
            pthread_detach(n3_th);
        }
    }
    pthread_mutex_unlock(&n3_mtx);
    /* The thread restores the base VBLANK on its next tick; enabling or
     * disabling only flips the flag (and starts the thread). Genlock's
     * thread stands down on n3_enabled itself - no call into it here, so
     * the two loops' mutexes are never taken in the other order. */
    printf("n3: %s (genlock %s while it runs)\n", on ? "enabled" : "disabled",
           on ? "stands down" : "may resume");
}
