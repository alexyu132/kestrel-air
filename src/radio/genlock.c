/* Genlock loop (air side). Design: DESIGN.md section 3.
 *
 * Control law, per 100 ms tick:
 *   - deadband |err| < 200 us: hold the trim.
 *   - else trim += clamp(Kp * err / line_us, slew), Kp = 0.02/tick,
 *     slew = 4 ppm/s expressed in lines (one line is ~875 ppm at
 *     1080p60, so 4 ppm/s = 0.0046 lines/s).
 *   - trim is a fractional line count, clamped to +/-1 line (+/-875 ppm
 *     authority). It is dithered onto whole lines: the applied VBLANK is
 *     base + 1 for one tick out of every 1/trim ticks, base otherwise, so
 *     the average rate is the trim. Dither granularity is one tick (6
 *     frames), so the phase ripple is at most ~88 us.
 *   - no command for 5 s (or enable(0)): restore the base VBLANK, zero
 *     the trim, and wait. The loop never steps the phase.
 *
 * The fpvOS sc231ai driver accepts VBLANK writes while streaming
 * (writable VBLANK, read back in the driver); the NT99235's does not,
 * and genlock=1 is no longer advertised for it. If a write is refused
 * the loop logs and disables itself; the ground then sees a static
 * error and must fall back to ClockLock alone (no step, no black
 * screen). Camera lock owns the VTS while it holds a grid: this loop
 * stands down then, exactly as it does for N3.
 */
#include "radio/genlock.h"

#include "common/clock.h"
#include "radio/n3.h"
#include "camera/camlock.h"
#ifdef KA_PLATFORM_AR9311
#include "backends/ar9311/camera.h"
#endif
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#define GL_TICK_US 100000u           /* 10 Hz */
#define GL_KP 0.02                   /* trim lines per tick per line of error */
#define GL_SLEW_LINES_PER_S 0.0046  /* ~4 ppm/s at 1142 lines */
#define GL_TRIM_MAX_LINES 1.0       /* +/-875 ppm authority */
#define GL_DEADBAND_US 200
#define GL_ERR_TIMEOUT_US 5000000u  /* 5 s without a command: disengage */

static pthread_mutex_t gl_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_t gl_th;
static int gl_started, gl_enabled = 1;
static int32_t gl_err_us;
static uint64_t gl_err_at;
static double gl_trim, gl_acc;
static int gl_base_vblank = -1, gl_applied, gl_failed;

static void *gl_thread(void *arg)
{
    (void)arg;
#ifdef KA_PLATFORM_AR9311
    uint64_t last_log = 0;
#endif
    for (;;) {
        usleep(GL_TICK_US);
        pthread_mutex_lock(&gl_mtx);
        int enabled = gl_enabled;
        int32_t err = gl_err_us;
        uint64_t at = gl_err_at;
        double trim = gl_trim, acc = gl_acc;
        pthread_mutex_unlock(&gl_mtx);

        uint64_t now = mono_us();
        /* N3 owns the camera VTS while it is enabled: stand down (restore
         * the base, zero the trim, idle) instead of fighting it. The
         * ground stops sending genlock errors while N3 is on, so without
         * this the loop would wait out its 5 s timeout first; with it the
         * handover restores the true base at once and N3 learns its base
         * off a clean VBLANK. The restore below only writes when this
         * loop itself applied a trim, so it cannot clobber N3's. */
        int n3_on = frameclock_n3_enabled();
        int camlock_on = camlock_active();
        if (!enabled || !at || now - at > GL_ERR_TIMEOUT_US || n3_on || camlock_on) {
            /* Disengaged: restore the base VBLANK once, then idle. */
            if (gl_applied || gl_base_vblank >= 0) {
                if (gl_base_vblank >= 0 && gl_applied && !camlock_on) {
#ifdef KA_PLATFORM_AR9311
                    ar9311_sensor_set_vblank(gl_base_vblank);
#endif
                }
                pthread_mutex_lock(&gl_mtx);
                gl_trim = gl_acc = 0;
                pthread_mutex_unlock(&gl_mtx);
                gl_applied = 0;
            }
            continue;
        }
#ifdef KA_PLATFORM_AR9311
        /* Read the timing first: it is what populates frame_lines /
         * frame_rows, which ar9311_sensor_vblank() reads. The old order
         * (vblank first, timing after) could never learn the base if
         * nothing else had read the timing yet. */
        uint32_t line_ps, rows, exp;
        if (ar9311_sensor_timing(&line_ps, &rows, &exp)) { continue; }
        if (gl_base_vblank < 0) {
            gl_base_vblank = ar9311_sensor_vblank();
            if (gl_base_vblank < 0) { continue; }
        }
        double line_us = (double)line_ps / 1e6;
        if (line_us <= 0) { continue; }

        if (err > GL_DEADBAND_US || err < -GL_DEADBAND_US) {
            /* Sign: err > 0 means the camera's frame starts late (the
             * ground sends err = target slack - slack, and the wire
             * convention is + = camera late), so the camera must run
             * faster to catch up: a shorter frame, a smaller VBLANK. A
             * positive trim lengthens the frame (applied VBLANK is base
             * + trim), so the step is negated. The DESIGN.md §3.4
             * pseudocode had this backwards (trim += Kp*err), and the
             * loop as landed copied it: a late camera was slowed further
             * and the loop diverged at the slew limit instead of
             * converging. No device ever ran the loop engaged (the ground
             * had no caller), so nothing in flight changes behaviour. */
            double step = -GL_KP * (double)err / line_us;
            double max_step = GL_SLEW_LINES_PER_S * (double)GL_TICK_US / 1e6;
            if (step > max_step) { step = max_step; }
            if (step < -max_step) { step = -max_step; }
            trim += step;
            if (trim > GL_TRIM_MAX_LINES) { trim = GL_TRIM_MAX_LINES; }
            if (trim < -GL_TRIM_MAX_LINES) { trim = -GL_TRIM_MAX_LINES; }
        }
        acc += trim;
        int apply = 0;
        if (acc >= 1.0) { apply = 1; acc -= 1.0; }
        else if (acc <= -1.0) { apply = -1; acc += 1.0; }
        if (apply != gl_applied) {
            if (ar9311_sensor_set_vblank(gl_base_vblank + apply)) {
                if (!gl_failed) {
                    fprintf(stderr, "genlock: VBLANK write refused, disabling\n");
                    gl_failed = 1;
                }
                pthread_mutex_lock(&gl_mtx);
                gl_enabled = 0;
                pthread_mutex_unlock(&gl_mtx);
                continue;
            }
            gl_applied = apply;
        }
        pthread_mutex_lock(&gl_mtx);
        gl_trim = trim; gl_acc = acc;
        pthread_mutex_unlock(&gl_mtx);
        if (now - last_log > 1000000u) {
            last_log = now;
            printf("genlock: err %d us trim %.3f lines vblank %d (base %d)\n",
                   err, trim, gl_base_vblank + gl_applied, gl_base_vblank);
        }
#else
        (void)err; (void)trim; (void)acc;
#endif
    }
    return NULL;
}

void frameclock_genlock_set(int32_t err_us)
{
    pthread_mutex_lock(&gl_mtx);
    gl_err_us = err_us;
    gl_err_at = mono_us();
    /* Re-arm: a VBLANK refusal latches gl_enabled off (the loop cannot
     * drive a camera that refuses writes), but the refusal may be
     * transient. A fresh ground command re-arms the loop, so a ground
     * re-engage revives it without a re-link or reboot; if the write is
     * refused again the loop disables itself again at once (and logs
     * again - gl_failed is cleared too). frameclock_genlock_enable() is
     * otherwise never called: no explicit off path exists, the 5 s
     * timeout covers it. */
    gl_enabled = 1;
    gl_failed = 0;
    if (!gl_started) {
        gl_started = 1;
        if (pthread_create(&gl_th, NULL, gl_thread, NULL)) {
            gl_started = 0;
            fprintf(stderr, "genlock: thread start failed\n");
        } else {
            pthread_detach(gl_th);
        }
    }
    pthread_mutex_unlock(&gl_mtx);
}

void frameclock_genlock_enable(int on)
{
    pthread_mutex_lock(&gl_mtx);
    gl_enabled = on ? 1 : 0;
    pthread_mutex_unlock(&gl_mtx);
}

int frameclock_genlock_driving(void)
{
    /* Driving means this loop owns the camera VTS: enabled and an error
     * fresh within 5 s. N3's thread stands down on this: after the ground
     * stops sending errors (it does, when N3 is on) this lasts at most
     * the 5 s timeout, so the handover costs at most that. The applied
     * gate in N3's base-learn is the one that guarantees a clean base;
     * this one keeps N3 from applying during the handover race. */
    pthread_mutex_lock(&gl_mtx);
    int d = gl_enabled && gl_err_at && mono_us() - gl_err_at <= GL_ERR_TIMEOUT_US;
    pthread_mutex_unlock(&gl_mtx);
    return d;
}

int frameclock_genlock_applied(void)
{
    pthread_mutex_lock(&gl_mtx);
    int a = gl_applied;
    pthread_mutex_unlock(&gl_mtx);
    return a;
}
