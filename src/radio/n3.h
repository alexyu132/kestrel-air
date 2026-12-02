/* N3: slave the air camera's frame phase to the radio's TDD frame, so the
 * last strip of a picture leaves the encoder just before a TDD video slot
 * opens instead of just after one closes. The ground enables it with
 * KA_CMD_TDD_PHASE (0x48, u8 on/off); this loop trims the sensor's VBLANK
 * (rate only, never a phase step) to close the phase error. Design:
 * fpv-latency-research/round4/n3-radio-slot-phase/DESIGN.md.
 *
 * The loop mirrors radio/genlock.c (10 Hz, deadband, slew-limited trim,
 * dithered onto whole lines, restore the base VBLANK + zero the trim on
 * disengage, self-disable if VBLANK writes are refused). It differs in
 * the error source (its own per-picture phase samples, not the ground's
 * error) and the sign (its error is target - phase, so the step is NOT
 * negated - see radio/n3_math.h).
 *
 * Ownership of the camera VTS (the one knob both loops want): exactly one
 * loop drives it at a time. While N3 is enabled, genlock's thread stands
 * down (it restores its base and idles); while genlock is driving (an
 * error fresh within 5 s), N3 stands down (it does not learn a base, does
 * not apply a trim, does not restore). The ground arbitrates too: it never
 * sends genlock errors while N3 is on, and refuses to enable genlock while
 * N3 is on. A handover therefore costs at most genlock's 5 s timeout, and
 * neither loop can learn a base off the other's applied trim: N3 learns
 * its base only once genlock has no trim applied.
 *
 * The loop is a rate-only trim of +/-1 line (+/-875 ppm) against a phase
 * that advances ~414 us a picture (the camera and TDD periods are
 * incommensurate), so it cannot hold the phase - the 5 s histogram gates
 * turning it on. With a uniform phase it chases noise at its slew limit
 * (a wandering rate, no harm beyond that); the rail latch below stops it
 * if the trim sits at the rail, which is the signature of fighting a
 * non-phase error.
 */
#pragma once
#include <stdint.h>

/* One picture's strip-out phase, on the radio clock, for the loop's median.
 * Called from the video thread on frame_end, next to tstat_phase. */
void frameclock_n3_note_phase(uint64_t ap_us, double period_us, unsigned gen);

/* 1: run the loop. 0: stop it and restore the base VBLANK. */
void frameclock_n3_enable(int on);

/* 1 while the loop is enabled (the ground asked for it). Genlock's thread
 * stands down on this. */
int frameclock_n3_enabled(void);
