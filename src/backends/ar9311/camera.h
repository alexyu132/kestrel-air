#pragma once
#include <stddef.h>
#include <stdint.h>
int ar9311_node(const char *name, char *path, size_t size);
// The encoder takes fpvOS Wave5 0041's side QP (Focus Mode): known once one is made.
extern int ar9311_side_qp;
int ar9311_controls_start(void);
int ar9311_controls_alive(void);
int ar9311_camera_set(unsigned command, int value);
// The sensor's mode as its driver has it: a line's time (ps), its rows, and
// the exposure now (lines). 0 when read, -1 when not.
int ar9311_sensor_timing(uint32_t *line_ps, uint32_t *rows, uint32_t *exposure_lines);
// The sensor's vertical blanking now, in lines; -1 when never read. The
// genlock actuator: one line is ~14.6 us of frame period at 1080p60.
int ar9311_sensor_vblank(void);
// Set the sensor's vertical blanking, in lines; 0 when set, -1 when not.
// UNVERIFIED: whether the sc231ai driver takes this while streaming.
int ar9311_sensor_set_vblank(int vblank);
// How long after row 0's capture the capture driver hands its buffer over
// (us), the stamp it puts on it; 0 when not known.
uint32_t ar9311_capture_lag_us(void);
