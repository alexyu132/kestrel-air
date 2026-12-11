#pragma once
#include <stdint.h>

// Ours: the camera's frames held on a grid the ground gives - its screen's
// refreshes (KA_CMD_CAM_LOCK, see camlock.c). Adopted from upstream
// gehee/kestrel-air bde1799, adapted: the actuator is the SC231AI's
// VBLANK (fpvOS writable-VBLANK driver), the fastest rate is clamped to
// nominal x 1.0135 (the native 540p trap), and a fault (write refused,
// readback mismatch, no convergence) disables the lock and restores the
// nominal frame length. Default off: with no grid from the ground the
// loop never writes the sensor, which is today's behaviour exactly.

// From the ground: on/off, a frame of the grid (us x 256) and a capture time
// on it (us on our clock, the low 32 bits of one near now).
void camlock_set(int enable, uint32_t period_q8, uint32_t anchor_low);
// A picture was captured at pts (us, our clock).
void camlock_capture(uint64_t pts_us);
// The camera runs a mode of this rate now (a new pipeline): where the lock
// goes back to, and what the sensor runs at until it is set again.
void camlock_nominal_fps(int fps);
// 1 while a grid is held (or being acquired): camera lock owns the camera
// VTS then, and genlock/N3 stand down. Exactly one VTS owner.
int camlock_active(void);
// The VBLANK the lock last wrote, lines; -1 when it has written none
// (for the 5 s log line).
int camlock_vblank(void);
