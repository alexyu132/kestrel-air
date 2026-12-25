// The radio queue question's timing and meaning (video/chipsample.h).
#include "check.h"
#include "video/chipsample.h"

void test_chipsample(void) {
    // Ring Cap off: never on this cadence, however long ago.
    CHECK(!chipsample_due(0, 0, 1000000));
    // On: every 4 ms with nothing waiting.
    CHECK(!chipsample_due(8, 0, CHIPSAMPLE_EVERY_US - 1));
    CHECK(chipsample_due(8, 0, CHIPSAMPLE_EVERY_US));
    // A slice waiting goes first...
    CHECK(!chipsample_due(8, 1, CHIPSAMPLE_EVERY_US));
    CHECK(!chipsample_due(4, 3, CHIPSAMPLE_STALE_US - 1));
    // ...but a ring that stays backed up still gets its figure, well inside
    // the 50 ms Ring Cap believes one for.
    CHECK(chipsample_due(4, 3, CHIPSAMPLE_STALE_US));
    CHECK(CHIPSAMPLE_STALE_US < 50000);

    // The rate's check: every 50 ms, and it waits its turn the same way.
    CHECK(!backlog_due(0, 49));
    CHECK(backlog_due(0, 50));
    CHECK(!backlog_due(1, 50));
    CHECK(!backlog_due(5, 65));
    CHECK(backlog_due(5, 66));

    // The slice just written is not backlog.
    CHECK(chipsample_ahead(12000, 9000) == 3000);
    CHECK(chipsample_ahead(9000, 9000) == 0);
    CHECK(chipsample_ahead(4000, 9000) == 0);     // part of it on the air already
    CHECK(chipsample_ahead(14213, 10213) == 4000); // failed half way: the queued half is off
    CHECK(chipsample_ahead(4000, 0) == 4000);     // the write failed: nothing of it queued
    CHECK(chipsample_ahead(4000, -1) == 4000);
    CHECK(chipsample_ahead(-1, 9000) == -1);      // unknown is never "empty"
}
