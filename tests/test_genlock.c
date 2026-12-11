// Genlock re-arm (radio/genlock.c): after the loop self-disables on a
// VBLANK refusal (gl_enabled = 0), a fresh ground command must revive it.
// frameclock_genlock_set() is the ground's command entry (commands.c,
// KA_CMD_GENLOCK); frameclock_genlock_driving() is the observable loop
// state (enabled and an error fresh within 5 s).
//
// The test drives the loop through its public API only. enable(0) stands
// in for the refusal latch (the only writer of gl_enabled = 0, and
// enable() itself has no other caller). The stub below stands in for the
// N3 loop, which genlock.c queries to stand down: returning 0 (N3 off)
// is the case under test. genlock.c is linked into the test binary (see
// the Makefile's TEST_SRCS); its thread starts on the first set() and
// idles on host (no KA_PLATFORM_AR9311, so no camera calls).
#include "check.h"

#include "radio/genlock.h"

/* Stand-in for radio/n3.c's frameclock_n3_enabled: N3 off. */
int frameclock_n3_enabled(void) { return 0; }
/* Stand-in for camera/camlock.c's camlock_active: no grid held. */
int camlock_active(void) { return 0; }

void test_genlock(void)
{
    /* A fresh ground command drives the loop. */
    frameclock_genlock_set(100);
    CHECK(frameclock_genlock_driving() == 1);
    /* The refusal latch: disabled, a stale-driving loop reports off. */
    frameclock_genlock_enable(0);
    CHECK(frameclock_genlock_driving() == 0);
    /* A fresh ground command re-arms it: without the re-arm in set()
     * this stays 0 until a re-link or reboot, and a ground re-engage
     * cannot revive the loop. */
    frameclock_genlock_set(100);
    CHECK(frameclock_genlock_driving() == 1);
    /* And it stays driving on the next command, as in normal operation. */
    frameclock_genlock_set(-50);
    CHECK(frameclock_genlock_driving() == 1);
    /* Leaving it driving is harmless: the detached thread idles once the
     * error goes stale (5 s), and the process exits right after. */
}
