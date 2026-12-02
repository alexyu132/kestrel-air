/* Genlock: slave the air camera's frame phase/rate to the ground panel's
 * vblank, over the shared radio clock. The ground sends KA_CMD_GENLOCK
 * (0x47) with its phase error in us (+ = the camera's frame starts late);
 * this loop trims the sensor's VBLANK (rate only, never a phase step) to
 * close it. Master is the ground panel; the camera is the slave. See
 * DESIGN.md section 3 (fpv-latency-research/round3/radio).
 *
 * The loop is rate-only by construction: it never jumps the frame phase,
 * so it cannot tear the picture or fight the ground's ClockLock with a
 * step. While genlock is engaged the ground must freeze its own panel
 * trim; on loss (no command for 5 s) this loop restores the base VBLANK
 * and ClockLock resumes from the frozen trim, no step.
 */
#pragma once
#include <stdint.h>

/* Latest phase error from the ground, us. Starts the loop on first call;
 * call at most once a second, with the ground's fresh error. */
void frameclock_genlock_set(int32_t err_us);

/* 1: run the loop (default). 0: stop it and restore the base VBLANK. */
void frameclock_genlock_enable(int on);

/* 1 while the loop currently owns the camera VTS: enabled and an error
 * fresh within 5 s. N3's thread stands down on this. */
int frameclock_genlock_driving(void);

/* The VBLANK trim this loop has applied now: -1, 0 or +1 lines. N3 learns
 * its base only once this is 0, so it never learns a base off genlock's
 * applied trim. */
int frameclock_genlock_applied(void);
