#pragma once
// Ours: the camera lock's arithmetic (camera/camlock.c), apart from the lock
// so it is tested without a camera (tests/test_camlock.c).
// Adopted from upstream gehee/kestrel-air bde1799 (camera/camlock_step.h),
// with the SC231AI clamps at the end added here.
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CAMLOCK_NERR        8       // captures whose errors are filtered (their median)
#define CAMLOCK_MAX_STEP_US 60.0    // the most a frame is made longer than the grid's
#define CAMLOCK_WRITE_MS    100     // the sensor's rate is set at most this often
#define CAMLOCK_INTEG_US    1000.0  // the most the integral holds, us of phase
#define CAMLOCK_FREE_N      128     // captures the camera's own rate is measured over
#define CAMLOCK_FREE_MIN    100     // ... and the fewest that make a measure

// A capture's place on the grid (a point every T us, one of them at anchor):
// us after the point nearest it, in [-T/2, T/2) - > 0 late, < 0 early.
static inline double camlock_phase(uint64_t pts_us, uint64_t anchor_us, double T) {
    double ph = fmod((double)(int64_t)(pts_us - anchor_us), T);
    if (ph < 0) ph += T;
    if (ph >= T / 2) ph -= T;
    return ph;
}

// The ground sends the low 32 bits of a grid point near now: the whole time,
// the one nearest ref (a capture just taken, or the clock).
static inline uint64_t camlock_anchor(uint32_t low, uint64_t ref_us) {
    return ref_us + (uint64_t)(int64_t)(int32_t)(low - (uint32_t)ref_us);
}

// The last captures' errors, for their median: one late slice or a hiccup of
// the capture stamp does not move the sensor.
typedef struct {
    double err[CAMLOCK_NERR];
    int n, idx;
} camlock_filter;

static inline void camlock_filter_add(camlock_filter *f, double e) {
    f->err[f->idx++ % CAMLOCK_NERR] = e;
    if (f->n < CAMLOCK_NERR) f->n++;
}

// The grid moved by d us (the ground follows its screen): the errors kept
// were against the old one.
static inline void camlock_filter_move(camlock_filter *f, double d, double T) {
    for (int i = 0; i < f->n; i++) {
        double e = f->err[i] - d;
        if (e >= T / 2) e -= T;
        if (e < -T / 2) e += T;
        f->err[i] = e;
    }
}

static inline int camlock_cmp(const void *a, const void *b) {
    const double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

static inline double camlock_filter_median(const camlock_filter *f) {
    double v[CAMLOCK_NERR];
    if (f->n < 1) return 0;
    memcpy(v, f->err, sizeof(double) * (size_t)f->n);
    qsort(v, (size_t)f->n, sizeof(double), camlock_cmp);
    return v[f->n / 2];
}

// The camera's own frame, us, from n of its capture stamps in order, all at one
// rate: their span over the pictures it holds, those counted from the median
// gap (a picture lost is a gap of two). 0: too few, or no rate in them.
static inline double camlock_free_period(const uint64_t *pts, int n) {
    double g[CAMLOCK_FREE_N];
    if (n < CAMLOCK_FREE_MIN || n > CAMLOCK_FREE_N) return 0;
    for (int i = 1; i < n; i++) g[i - 1] = (double)(int64_t)(pts[i] - pts[i - 1]);
    qsort(g, (size_t)(n - 1), sizeof(double), camlock_cmp);
    const double med = g[(n - 1) / 2];
    if (med <= 0) return 0;
    const double span = (double)(int64_t)(pts[n - 1] - pts[0]);
    const double k = floor(span / med + 0.5);
    return k >= n - 1 ? span / k : 0;
}

// A sensor runs a little off the rate asked of it: a "120 fps" mode is 120.16
// by the clock (its frame a whole number of lines, its clock its own). scale
// is its real frame over the one asked, measured with the camera left alone
// (camlock_free_period at its mode's rate); 1 where that does not hold.
static inline double camlock_scale(double free_period_us, double nominal_fps) {
    const double sc = free_period_us * nominal_fps / 1e6;
    return sc > 0.98 && sc < 1.02 ? sc : 1;
}

// What is left after that: the sensor counts whole lines, so the frame wanted
// lies between two it can make, and the rate asked has to sit just where it
// changes from one to the other.
typedef struct {
    double integ;       // us of phase
} camlock_state;

// One sensor write: the frame rate to ask for, with the captures e us from the
// grid (camlock_phase's median), a frame of the grid T us, the sensor taking
// no rate over fastest_fps in this mode, and its frames scale of what is asked.
//
// It can be slowed by CAMLOCK_MAX_STEP_US a frame but sped up only to its
// fastest - a few us a frame on a screen near the camera's own rate. So far
// late it falls back to the next point of the grid instead of catching up with
// this one: where that is the quicker way, but never from under an eighth of
// a frame - falling back takes the pictures through the whole refresh, and a
// grid that moved a little is better caught up with slowly.
//
// The gain is for a write every CAMLOCK_WRITE_MS: half the error by the next.
static inline double camlock_rate(camlock_state *s, double e, double T, double fastest_fps, double scale) {
    double up = T - 1e6 / fastest_fps * scale;      // the most a frame can be shorter than the grid's
    if (up < 0) up = 0;
    double far = T * up / (up + CAMLOCK_MAX_STEP_US);
    if (far < T / 8) far = T / 8;
    if (e > far) e -= T;
    const double gain = 0.5 * T / (CAMLOCK_WRITE_MS * 1000.0);
    // Learnt only near the grid (a pull-in would wind it up), and not into a
    // limit: what the sensor cannot do, the integral must not ask for harder.
    if (fabs(e) < 500) {
        double i = s->integ + 0.05 * e;
        if (i > CAMLOCK_INTEG_US) i = CAMLOCK_INTEG_US;
        if (i < -CAMLOCK_INTEG_US) i = -CAMLOCK_INTEG_US;
        const double raw = -gain * (e + i);
        if ((raw <= CAMLOCK_MAX_STEP_US && raw >= -up) || fabs(i) < fabs(s->integ)) s->integ = i;
    }
    // Late (e > 0): shorter frames bring the next captures earlier.
    double step = -gain * (e + s->integ);
    if (step > CAMLOCK_MAX_STEP_US) step = CAMLOCK_MAX_STEP_US;
    if (step < -up) step = -up;
    double fps = scale * 1e6 / (T + step);
    if (fps > fastest_fps) fps = fastest_fps;
    return fps;
}

// Whether a camera whose mode runs at nominal_fps, really fastest_fps at most
// (the fastest rate it takes, over its scale), can be held on a grid of T us:
// no faster than it goes, and no more than 1.5% under its mode's rate - the
// encoder and the ground still take it for that mode.
static inline int camlock_in_reach(double T, double nominal_fps, double fastest_fps) {
    if (T <= 0) return 0;
    const double fps = 1e6 / T;
    return fps <= fastest_fps * 1.0005 && fps >= nominal_fps * 0.985;
}

// Ours (not upstream): the SC231AI fastest-rate clamp. The native 540p60
// keeps nominal VTS 1125 with 540 rows, so a driver-range fastest would
// read 118 fps and the law would make wild cadence excursions; the lock
// may ask at most nominal x 1.0135 (1080p60: VTS 1110, vblank 30, the
// driver's floor; 540p60: VTS 1110, vblank 570). The slow side is
// CAMLOCK_MAX_STEP_US a frame, as upstream.
#define CAMLOCK_FASTEST_RATIO 1.0135
static inline double camlock_fastest_fps_clamped(double nominal_fps) {
    return nominal_fps * CAMLOCK_FASTEST_RATIO;
}
// The VBLANK (lines) for a frame period, defence in depth beside the
// driver's own range: rounded to whole lines, never under the fastest
// clamp's frame, never over nominal + CAMLOCK_MAX_STEP_US of lines.
static inline int camlock_vblank_for(double period_us, double line_us, int rows,
                                     int nominal_vts) {
    if (line_us <= 0 || rows <= 0 || nominal_vts <= rows) return -1;
    int vts = (int)(period_us / line_us + 0.5);
    const int min_vts = (int)(nominal_vts / CAMLOCK_FASTEST_RATIO);  // 1125 -> 1110
    const int max_vts = nominal_vts + (int)(CAMLOCK_MAX_STEP_US / line_us);
    if (vts < min_vts) vts = min_vts;
    if (vts > max_vts) vts = max_vts;
    return vts - rows;
}
