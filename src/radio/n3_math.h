/* N3 (radio-slot camera phase) control math: pure, dependency-free, so the
 * host tests (tests/test_n3.c) can check it without the radio or the sensor.
 * The loop itself is radio/n3.c, which mirrors radio/genlock.c.
 *
 * Sign convention (the one that matters - genlock's is the opposite):
 *   err = wrap(target_phase - phase, T), so err > 0 means strip-out is
 *   EARLY (before the target). An early strip-out wants a slower camera
 *   (a longer frame, a larger VBLANK, a larger trim), so the step has the
 *   SAME sign as err: step = +Kp * err / line_us. Genlock's error is
 *   + = camera late, so its step is negated; this loop's error is
 *   target - phase, so it is not. A late camera (err < 0) gets a negative
 *   step in both loops.
 */
#pragma once
#include <math.h>
#include <stdlib.h>

#define N3_DEADBAND_US 150.0    /* |err| below this: hold the trim */
#define N3_KP 0.02              /* trim lines per tick per line of error */
#define N3_SLEW_LINES_PER_S 0.0046  /* ~4 ppm/s at 1142 lines, as genlock */
#define N3_TRIM_MAX_LINES 1.0  /* +/-875 ppm authority, as genlock */
#define N3_TARGET_MARGIN_US 100.0   /* ready this far before the window opens */

/* Where x falls in [-T/2, T/2). */
static inline double n3_wrap(double x, double T) {
    x = fmod(x, T);
    if (x >= T / 2) x -= T;
    if (x < -T / 2) x += T;
    return x;
}

/* The target strip-out phase: the video window opens W before its end phi,
 * and the strip should be ready a margin before that. In [0, T). */
static inline double n3_target_phase(double phi, double vlen, double T) {
    double t = fmod(phi - vlen - N3_TARGET_MARGIN_US, T);
    if (t < 0) t += T;
    return t;
}

/* The circular median of n phases in [0, T): the middle sample of the
 * tightest run of n consecutive samples in circular order. For clustered
 * data that is the cluster's median; for uniform data (the incommensurate
 * periods' case) every run spans ~T and the answer is arbitrary but
 * deterministic - the loop then chases noise at its slew limit, which is
 * why the histogram gates turning it on. n < 1: 0. */
static inline double n3_circ_median(const double *ph, int n, double T) {
    if (n < 1 || T <= 0) return 0;
    double *a = (double *)malloc(sizeof(double) * (size_t)(2 * n));
    if (!a) return 0;
    for (int i = 0; i < n; i++) a[i] = ph[i];
    /* Insertion sort: n <= 64, and the loop runs at 10 Hz. */
    for (int i = 1; i < n; i++) {
        double v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
        a[j + 1] = v;
    }
    for (int i = 0; i < n; i++) a[n + i] = a[i] + T;
    int best = 0;
    double best_span = a[n - 1] - a[0];
    for (int i = 1; i < n; i++) {
        double span = a[i + n - 1] - a[i];
        if (span < best_span) { best_span = span; best = i; }
    }
    double m = a[best + n / 2];
    free(a);
    m = fmod(m, T);
    if (m < 0) m += T;
    return m;
}

/* One tick's trim step, lines, clamped to the slew limit: +Kp * err / line_us
 * (same sign as err - see the header comment). line_us <= 0: 0. */
static inline double n3_step(double err_us, double line_us, double max_step) {
    if (line_us <= 0) return 0;
    double s = N3_KP * err_us / line_us;
    if (s > max_step) s = max_step;
    if (s < -max_step) s = -max_step;
    return s;
}
