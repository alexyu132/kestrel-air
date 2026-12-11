// The whole air side: start-up and the pipeline's size and rate.
#pragma once
#include <signal.h>

int  app_run(volatile sig_atomic_t *keep_running);
void app_ch0_remap(int *w, int *h, int *fps);
// A new output size or rate, the encoder stopped first. w/h/fps come back
// as the mode that actually runs: a 960x540@60 the pipeline cannot make
// falls back to 1920x1080@60 in them (app.c), so what a caller stores and
// reports is the truth. -1: no pipeline runs (the fallback's failed too,
// and w/h/fps are the 1080p60 it will be retried as).
int  app_set_sensor_res(int *w, int *h, int *fps, int angle);
// The native 960x540@60 failed past the pipeline - the encoder channel, or
// no frames from it: back to 1920x1080@60, stored and reported as such, for
// the read loop to make its next channel in. 0: 1080p60 runs.
int  app_fallback_1080(const char *why);
