// The rest of the air unit, for the tests that build video.c and stats.c as
// they are: a healthy link, a camera with nothing to say.
#pragma once
#include "app/state.h"
#include "camera/image.h"
#include "common/clock.h"
#include "kestrel_air.h"
#include "radio/client.h"
#include "radio/radio.h"
#include "video/internal.h"
#include "video/video.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int bad;
#define CHECK(c) do { if (!(c)) { bad++; dprintf(2, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

bbc_sock radio_video, radio_ctrl;
unsigned image_max_exposure_us;
const char *imu_dev;
int image_antiflicker_hz(void) { return 0; }
void image_get_info(image_isp_info *i) { memset(i, 0, sizeof *i); }
void imu_stats(uint64_t *a, uint32_t *b, uint32_t *c, double *d, uint64_t *e, uint64_t *f) { *a = *e = *f = 0; *b = *c = 0; *d = 0; }

// The log so far.
static const char *log_path;
static const char *log_text(void) {
    static char t[1 << 20];
    fflush(stdout);
    FILE *f = fopen(log_path, "r");
    const size_t n = f ? fread(t, 1, sizeof t - 1, f) : 0;
    if (f) fclose(f);
    t[n] = 0;
    return t;
}
static void log_to(const char *path) {
    log_path = path;
    if (!freopen(path, "w", stdout)) { perror(path); exit(1); }
    setvbuf(stdout, NULL, _IOLBF, 0);
}
