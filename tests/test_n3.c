// N3 control math (radio/n3_math.h): the wrap, the target phase, the
// circular median and the trim step. The sign is the point: err is
// target - phase, so the step has the SAME sign as err (an early strip-out
// wants a slower camera), the opposite of genlock's, whose error is
// + = camera late.
#include <math.h>

#include "check.h"
#include "radio/n3_math.h"

void test_n3(void) {
    const double T = 3250.56;
    /* Wrap: into [-T/2, T/2). */
    CHECK(fabs(n3_wrap(100, T) - 100) < 1e-9);
    CHECK(fabs(n3_wrap(2000, T) - (2000 - T)) < 1e-9);
    CHECK(fabs(n3_wrap(-2000, T) - (-2000 + T)) < 1e-9);
    CHECK(fabs(n3_wrap(T, T)) < 1e-9);
    CHECK(fabs(n3_wrap(T / 2, T) + T / 2) < 1e-9);
    CHECK(fabs(n3_wrap(-T / 2, T) + T / 2) < 1e-9);
    /* Target: the window opens W before its end phi, ready a margin
     * before that. */
    CHECK(fabs(n3_target_phase(3000, 1500, T) - 1400) < 1e-9);
    CHECK(fabs(n3_target_phase(100, 1500, T) - (100 - 1500 - 100 + T)) < 1e-9);
    CHECK(fabs(n3_target_phase(1600, 1500, T) - 0) < 1e-9);
    /* Circular median: a plain cluster. */
    {
        double s[] = { 100, 110, 105, 95, 102 };
        CHECK(fabs(n3_circ_median(s, 5, T) - 102) < 1e-9);
    }
    /* A cluster straddling the 0/T wrap: the median stays in the cluster. */
    {
        double s[] = { 3230, 3240, 5, 10, 20 };
        double m = n3_circ_median(s, 5, T);
        CHECK(fabs(n3_wrap(m, T)) < 100);
    }
    /* Uniform samples: defined and in range (the loop chases noise then). */
    {
        double s[] = { 0, 650, 1300, 1950, 2600 };
        double m = n3_circ_median(s, 5, T);
        CHECK(m >= 0 && m < T);
    }
    CHECK(n3_circ_median(NULL, 0, T) == 0);
    /* Step: same sign as err, clamped to the slew, 0 without a line time. */
    CHECK(fabs(n3_step(100, 14.6, 1.0) - 0.02 * 100 / 14.6) < 1e-9);
    CHECK(fabs(n3_step(-100, 14.6, 1.0) + 0.02 * 100 / 14.6) < 1e-9);
    CHECK(fabs(n3_step(1000, 14.6, 0.00046) - 0.00046) < 1e-12);
    CHECK(fabs(n3_step(-1000, 14.6, 0.00046) + 0.00046) < 1e-12);
    CHECK(n3_step(100, 0, 1.0) == 0);
    /* The deadband the caller applies. */
    CHECK(N3_DEADBAND_US == 150.0);
    CHECK(N3_TRIM_MAX_LINES == 1.0);
}
