#include "check.h"
#include "video/stats.h"

// Chip/ring percentile index (video/stats.h, run 41): q*(n-1)/1000
// on the sorted samples, clamped, -1 empty.
void test_queue_pct(void) {
    const int v[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 100};
    CHECK(tstat_pct_sorted(v, 11, 0) == 0);
    CHECK(tstat_pct_sorted(v, 11, 500) == 5);
    CHECK(tstat_pct_sorted(v, 11, 900) == 9);
    CHECK(tstat_pct_sorted(v, 11, 950) == 9);
    CHECK(tstat_pct_sorted(v, 11, 990) == 9);
    CHECK(tstat_pct_sorted(v, 11, 1000) == 100);
    CHECK(tstat_pct_sorted(v, 11, -5) == 0);
    CHECK(tstat_pct_sorted(v, 11, 5000) == 100);
    CHECK(tstat_pct_sorted(v, 1, 950) == 0);
    CHECK(tstat_pct_sorted(v, 0, 500) == -1);
    CHECK(tstat_pct_sorted(0, 3, 500) == -1);
}
