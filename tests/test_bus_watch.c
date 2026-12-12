#include "radio/bus_watch.h"
#include "check.h"

void test_bus_watch(void) {
    int rebased = -1;
    // Ordinary counting up.
    CHECK(bus_counter_delta(10, 4, &rebased) == 6 && rebased == 0);
    CHECK(bus_counter_delta(4, 4, &rebased) == 0 && rebased == 0);
    // Backwards (stats re-based): delta 0, flagged - never the
    // unsigned-underflow billions that used to read as a wedge.
    CHECK(bus_counter_delta(2, 1000000, &rebased) == 0 && rebased == 1);
    CHECK(bus_counter_delta(0, 1, &rebased) == 0 && rebased == 1);
    // No flag wanted.
    CHECK(bus_counter_delta(7, 7, 0) == 0);
}
