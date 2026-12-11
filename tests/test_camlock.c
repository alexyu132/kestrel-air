#include "camera/camlock_step.h"
#include "check.h"

// A sensor as the lock sees it: frames of whole lines, the rate asked turned
// into a line count (rounded down: never slower than asked), a rate over its
// fastest refused and the last one kept. Its lines run fast times shorter
// than its driver thinks, so its frames come out that much shorter than asked.
typedef struct {
    double line_us, fast;
    int min_lines, lines;
} sensor;

static void sensor_ask(sensor *s, double fps) {
    const int l = (int)(1e6 / fps / s->line_us);
    if (l >= s->min_lines) s->lines = l;
}
static double sensor_frame(const sensor *s) { return s->lines * s->line_us / s->fast; }

// The lock as camlock.c runs it, on that sensor: the camera's own rate
// measured first, then a grid of T us with the camera start_us after one of
// its points, for secs seconds. Returns the worst capture error (us) over the
// last half.
static double run(double T, double line_us, int min_lines, double fast, double nominal, double start_us, double secs) {
    sensor s = { line_us, fast, min_lines, 0 };
    sensor_ask(&s, nominal);
    uint64_t pts[CAMLOCK_FREE_N];
    for (int i = 0; i < CAMLOCK_FREE_MIN; i++) pts[i] = (uint64_t)(1e9 + i * sensor_frame(&s) + 0.5);
    const double scale = camlock_scale(camlock_free_period(pts, CAMLOCK_FREE_MIN), nominal);
    const double asked_max = 1e6 / (min_lines * line_us);
    camlock_filter f = { { 0 }, 0, 0 };
    camlock_state st = { 0 };
    const uint64_t anchor = 5000000000ull;
    double t = (double)anchor + 1000 * T + start_us, set_t = t, worst = 0;
    const double end = t + secs * 1e6, half = t + secs * 5e5;
    while (t < end) {
        const double e = camlock_phase((uint64_t)(t + 0.5), anchor, T);
        camlock_filter_add(&f, e);
        if (t >= half && fabs(e) > worst) worst = fabs(e);
        if (f.n >= 3 && t - set_t >= CAMLOCK_WRITE_MS * 1000.0) {
            sensor_ask(&s, camlock_rate(&st, camlock_filter_median(&f), T, asked_max, scale));
            set_t = t;
        }
        t += sensor_frame(&s);
    }
    return worst;
}

void test_camlock(void) {
    // A capture's place on the grid.
    CHECK(camlock_phase(1000, 0, 8000) == 1000);
    CHECK(camlock_phase(7000, 0, 8000) == -1000);
    CHECK(camlock_phase(16000 + 30, 0, 8000) == 30);
    CHECK(camlock_phase(100, 500, 8000) == -400);          // before the anchor
    CHECK(camlock_phase(4000, 0, 8000) == -4000);          // half a frame: early
    // The anchor's low 32 bits, back to the time nearest a reference - across
    // the 32-bit wrap either way.
    CHECK(camlock_anchor(0x00000010u, 0x1ffffff00ull) == 0x200000010ull);
    CHECK(camlock_anchor(0xfffffff0u, 0x200000100ull) == 0x1fffffff0ull);
    CHECK(camlock_anchor(0x12345678u, 0x512345000ull) == 0x512345678ull);

    // The filter: a median, and errors moved with the grid.
    camlock_filter f = { { 0 }, 0, 0 };
    CHECK(camlock_filter_median(&f) == 0);
    const double es[] = { 10, 12, 900, 11, 9 };
    for (int i = 0; i < 5; i++) camlock_filter_add(&f, es[i]);
    CHECK(camlock_filter_median(&f) == 11);
    camlock_filter_move(&f, 100, 8000);
    CHECK(camlock_filter_median(&f) == -89);
    camlock_filter_move(&f, 3950, 8000);                   // past half a frame: they wrap
    CHECK(camlock_filter_median(&f) == 8000 - 90 - 3950);  // (the 900 one, now -3150, is the least)

    // In reach: no faster than the sensor goes, no more than 1.5% under its mode.
    CHECK(camlock_in_reach(1e6 / 120.0, 120, 120.3));
    CHECK(camlock_in_reach(1e6 / 119.88, 120, 120.3));
    CHECK(camlock_in_reach(1e6 / 120.3, 120, 120.3));
    CHECK(!camlock_in_reach(1e6 / 120.5, 120, 120.3));
    CHECK(!camlock_in_reach(1e6 / 100.0, 120, 120.3));
    CHECK(!camlock_in_reach(0, 120, 120.3));

    // The camera's own frame from its stamps: 120.16 fps, one picture lost.
    {
        uint64_t pts[CAMLOCK_FREE_N];
        const double fr = 1e6 / 120.16;
        for (int i = 0; i < CAMLOCK_FREE_N; i++) pts[i] = (uint64_t)(7e9 + (i < 60 ? i : i + 1) * fr + 0.5);
        const double p = camlock_free_period(pts, CAMLOCK_FREE_N);
        CHECK(fabs(p - fr) < 0.02);
        CHECK(camlock_free_period(pts, CAMLOCK_FREE_MIN - 1) == 0);      // too few
        CHECK(fabs(camlock_scale(p, 120) - 120 / 120.16) < 1e-5);
        CHECK(camlock_scale(1e6 / 100, 120) == 1);                        // not that mode's camera
    }

    // Late: shorter frames (a higher rate); early: longer. Never over the fastest.
    camlock_state st = { 0 };
    const double T = 1e6 / 120.0;
    CHECK(camlock_rate(&st, 30, T, 121, 1) > 120.0);
    st.integ = 0;
    CHECK(camlock_rate(&st, -30, T, 121, 1) < 120.0);
    st.integ = 0;
    CHECK(camlock_rate(&st, 3000, T, 120.01, 1) <= 120.01);
    // A little late with next to no room to catch up: it still catches up...
    st.integ = 0;
    CHECK(camlock_rate(&st, 600, T, 120.01, 1) >= 120.0);
    // ... far late, it falls back a frame (slower).
    st.integ = 0;
    CHECK(camlock_rate(&st, 3000, T, 120.01, 1) < 120.0);
    // With room to catch up, the quicker way: 3 ms at 40 us a frame is caught up with.
    st.integ = 0;
    CHECK(camlock_rate(&st, 3000, T, 1e6 / (T - 40), 1) > 120.0);
    // The slowest it is made: a frame CAMLOCK_MAX_STEP_US longer.
    st.integ = 0;
    CHECK(fabs(1e6 / camlock_rate(&st, -4000, T, 121, 1) - (T + CAMLOCK_MAX_STEP_US)) < 1e-6);
    // A sensor whose frames come out 0.13% short is asked for a rate that much lower.
    st.integ = 0;
    CHECK(fabs(camlock_rate(&st, 0, T, 121, 0.9987) - 120 * 0.9987) < 1e-9);
    // The integral does not wind up against the fastest rate.
    st.integ = 0;
    for (int i = 0; i < 1000; i++) camlock_rate(&st, 40, T, 120.0, 1);
    CHECK(fabs(st.integ) < 10);

    // On a sensor: an 864p120 window of 1040 lines, 1035 at its fastest, its
    // "120 fps" really 120.16 - against screens at 120.00, 119.88, 120.19 and
    // 120.50 Hz, from every quarter of a frame. Within 150 us of the grid for
    // the last half of 20 s: a line is 8 us a frame, so some 100 us between
    // two writes.
    const double line = 1e6 / 120.0 / 1040, fast = 120.16 / 120;
    const double hz[] = { 120.0, 119.88, 120.19, 120.5 };
    for (int h = 0; h < 4; h++)
        for (int q = 0; q < 4; q++) {
            const double Ts = 1e6 / hz[h];
            const double w = run(Ts, line, 1035, fast, 120, q * Ts / 4 + 17, 20);
            if (w >= 150) printf("camlock: %.2f Hz from %d/4: worst %.0f us\n", hz[h], q, w);
            CHECK(w < 150);
        }
    // The same with a driver that takes no rate over its mode's (no
    // <sensor>_fastest_fps): the 120.00 Hz screen is still within reach, by
    // the camera's own 120.16.
    for (int q = 0; q < 4; q++) {
        const double Ts = 1e6 / 120.0;
        const double w = run(Ts, line, 1040, fast, 120, q * Ts / 4 + 17, 30);
        if (w >= 150) printf("camlock: 120 Hz, no faster than asked, from %d/4: worst %.0f us\n", q, w);
        CHECK(w < 150);
    }
    // And a 100 fps mode (really 100.13) on a 100 Hz screen.
    {
        const double l100 = 1e6 / 100.0 / 1250, Ts = 1e6 / 100.002;
        const double w = run(Ts, l100, 1250, 100.13 / 100, 100, 4000, 30);
        if (w >= 150) printf("camlock: 100 Hz: worst %.0f us\n", w);
        CHECK(w < 150);
    }
    // A screen faster than the sensor goes is never held (and is not asked:
    // camlock_in_reach) - the camera just runs its fastest.
    CHECK(run(1e6 / 121.5, line, 1035, fast, 120, 0, 5) > 1000);

    // Ours: the SC231AI clamps. 1080p60 nominal VTS 1125 (vblank 45):
    // fastest is VTS 1110 (vblank 30, the driver floor), slowest nominal
    // + 4 lines (60 us at 14.815 us/line). The binned 540p60 keeps VTS
    // 1125 with 540 rows: fastest vblank 570, NOT the 30 the driver
    // range alone would allow (118 fps).
    CHECK(fabs(camlock_fastest_fps_clamped(60) - 60.81) < 1e-9);
    CHECK(camlock_vblank_for(1e6 / 118.0, 14.815, 1080, 1125) == 30);
    CHECK(camlock_vblank_for(1e6 / 118.0, 14.815, 540, 1125) == 570);
    CHECK(camlock_vblank_for(1e6 / 60.0, 14.815, 1080, 1125) == 45);
    CHECK(camlock_vblank_for(1e6 / 60.0, 14.815, 540, 1125) == 585);
    CHECK(camlock_vblank_for(1e6 / 30.0, 14.815, 1080, 1125) == 49);
    // A 60 Hz grid is out of reach in the 720p90 mode (1:1 only).
    CHECK(!camlock_in_reach(1e6 / 60.0, 90, camlock_fastest_fps_clamped(90)));
    CHECK(camlock_in_reach(1e6 / 60.0, 60, camlock_fastest_fps_clamped(60)));

    // Ours: settle on SC231AI geometry at 60 Hz (line 14.815 us, VTS
    // 1125, fastest 1110, slowest +60 us/frame, writes every 100 ms,
    // median-of-8, sensor clock 200 ppm fast, panel period trimmed
    // 100 ppm off nominal). From any start phase the median error must
    // be inside 200 us within 4.5 s of the first write (the free-rate
    // measure before it is ~1.8 s on the unit) and stay within 200 us.
    // Assumptions: pts exact, VTS writes latch next frame, no link
    // jitter in the capture stamps. This is a sim, not a measurement.
    for (int q = 0; q < 8; q++) {
        const double T = 1e6 / 60.0 * 1.0001, line60 = 14.815;
        const double asked_max = camlock_fastest_fps_clamped(60);
        camlock_filter f60 = { { 0 }, 0, 0 };
        camlock_state st60 = { 0 };
        const uint64_t anchor60 = 5000000000ull;
        double t = (double)anchor60 + 1000 * T + q * T / 8 + 17;
        double set_t = t, settle_t = -1, worst = 0, last_bad = t;
        const double t0 = t;
        int vts = 1125;
        const double scale60 = 1.0 / 1.0002;  // frames 200 ppm short
        while (t < (double)anchor60 + 1000 * T + 12e6) {
            const double e = camlock_phase((uint64_t)(t + 0.5), anchor60, T);
            camlock_filter_add(&f60, e);
            const double med = camlock_filter_median(&f60);
            if (f60.n >= 8 && fabs(med) >= 200) last_bad = t;
            if (t - last_bad > 2e6 && fabs(e) > worst) worst = fabs(e);
            if (f60.n >= 3 && t - set_t >= CAMLOCK_WRITE_MS * 1000.0) {
                const double fps = camlock_rate(&st60, med, T, asked_max, scale60);
                const int vb = camlock_vblank_for(1e6 / fps, line60, 1080, 1125);
                CHECK(vb >= 30 && vb <= 49);
                vts = 1080 + vb;
                set_t = t;
            }
            t += vts * line60 * scale60;
        }
        settle_t = last_bad;
        const double settle_s = (settle_t - t0) / 1e6;
        printf("camlock sim 60 Hz start %d/8: settle %.2f s, worst after %.0f us\n",
               q, settle_s, worst);
        CHECK(settle_s < 4.5);
        CHECK(worst < 250);
    }
}
