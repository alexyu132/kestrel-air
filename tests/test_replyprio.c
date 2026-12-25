// The priority the radio's replies are read at (radio/replyprio.h).
#include "check.h"
#include "radio/replyprio.h"

void test_replyprio(void) {
    CHECK(reply_prio(REPLY_PRIO) == REPLY_PRIO);
    CHECK(reply_prio(0) == 0);          // none, as before
    CHECK(reply_prio(-5) == 31);        // a mistake, not a way to turn it off
    CHECK(reply_prio(1) == 31);         // at or below the send thread it would not help it
    CHECK(reply_prio(30) == 31);
    CHECK(reply_prio(31) == 31);
    CHECK(reply_prio(35) == 35);
    CHECK(reply_prio(49) == 49);
    CHECK(reply_prio(50) == 49);        // never level with the kernel's SDIO threads
    CHECK(reply_prio(99) == 49);
}
