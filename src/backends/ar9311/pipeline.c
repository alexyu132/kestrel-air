// Linux owns sensor clocks, reset, CSI, ISP and capture buffers. The launcher
// loads those drivers; this backend verifies the supported camera before use.
#include "camera/pipeline.h"
#include "camera/camlock_step.h"
#include "backends/ar9311/camera.h"
#include "camera/image.h"
#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <stdlib.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int capture_w = 1920, capture_h = 1080;   // the mode the pipeline was made for
static int binned544;   // bench variant: next 540p loads sensor binned 960x544 (camera_binned544_set)
static int debug540_variant;  // TEMPORARY debug540 variant 0-5 (camera_debug540_set); 0 = normal
static int debug540_pokes;    // TEMPORARY debug540 ratio/enable/outgeom presets, re-written at each 540p create (a driver reload resets the parameters)
static int binning_filter_wanted;  // the Binning Filter toggle's state, for the debug540 BIN GATE variant
static void debug540_write(const char *path, int value);       // TEMPORARY debug540
static void camera_binning_filter_apply(int on);

// The sensor the launcher found (KA_SENSOR, its driver's name): the P1 Air has
// an SC231AI (fpvOS sc231ai) or an NT99235 (ml-kernel nt99235) behind one
// device tree node. Its subdevice is named after its driver, "<driver> <bus>".
const char *camera_sensor_name(void) {
    static const char *name;
    if (!name) {
        const char *e = getenv("KA_SENSOR");
        name = e && *e && !strchr(e, '/') ? e : "sc231ai";
    }
    return name;
}

// Node lookup by sysfs name. The sensor's subdevice name is its
// driver's ("<driver> <bus>" expected), but on the real unit that
// exact form found 0 nodes (2026-12-10 device log) while ml-aed saw
// the SC231AI - so match the sensor case-insensitively, as a prefix
// or contained, and on failure log every name present (rate-limited
// per name) so the next bench names the actual convention instead
// of repeating "found 0".
static int sensor_name_match(const char *v, const char *name) {
    const size_t len = strlen(name);
    if (!strcasecmp(v, name)) return 1;
    if (!strncasecmp(v, name, len) && (v[len] == ' ' || v[len] == '-' || v[len] == '_'))
        return 1;
    // Contained, e.g. a bus-qualified or vendor-prefixed entity name.
    for (const char *s = v; *s; s++)
        if (!strncasecmp(s, name, len)) return 1;
    return 0;
}
int ar9311_node(const char *name, char *path, size_t size) {
    DIR *d = opendir("/sys/class/video4linux");
    struct dirent *e;
    int n = 0;
    char seen[512] = "";
    if (!d) {
        fprintf(stderr, "camera: /sys/class/video4linux unreadable (%m)\n");
        return -1;
    }
    const int sensor = !strcmp(name, camera_sensor_name());
    while ((e = readdir(d))) {
        char p[512], v[128];
        snprintf(p, sizeof(p), "/sys/class/video4linux/%s/name", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(v, sizeof(v), f)) {
            v[strcspn(v, "\r\n")] = 0;
            if (seen[0] && strlen(seen) < sizeof(seen) - 140)
                strncat(seen, ", ", sizeof(seen) - strlen(seen) - 1);
            if (strlen(seen) < sizeof(seen) - 140) {
                strncat(seen, e->d_name, sizeof(seen) - strlen(seen) - 1);
                strncat(seen, "=", sizeof(seen) - strlen(seen) - 1);
                strncat(seen, v, sizeof(seen) - strlen(seen) - 1);
            }
            if (!strcmp(v, name) || (sensor && sensor_name_match(v, name))) {
                if (snprintf(path, size, "/dev/%s", e->d_name) >= (int)size) n = 2;
                else n++;
            }
        }
        fclose(f);
    }
    closedir(d);
    if (n != 1) {
        static char last_name[64];
        static int last_n = -1;
        fprintf(stderr, "camera: expected one %s node, found %d\n", name, n);
        if (strcmp(last_name, name) || last_n != n) {
            snprintf(last_name, sizeof(last_name), "%s", name);
            last_n = n;
            fprintf(stderr, "camera: video4linux nodes present: %s\n",
                    seen[0] ? seen : "(none)");
        }
    }
    return n == 1 ? 0 : -1;
}
int camera_sensor_probe(void) { char p[128]; return ar9311_node(camera_sensor_name(), p, sizeof(p)); }

// The sensor's mode is chosen when its driver loads (fpvOS sc231ai's mode
// parameter): the capture chain behind it is brought up once and never torn
// down, so another mode is the camera drivers reloaded with it
// (ar9311-camera-load), with nothing of them open - the encoder stopped and
// the AE and AWB services paused, as app_set_sensor_res does first. The
// ISP's image settings are module and debugfs state: set again after.
static char loaded_mode[16];
// The CVISP scaler state as loaded (ar-cvisp scaler540): 1 in the 540p60
// pipeline mode, 0 otherwise, -1 where the parameter is absent (a capture
// driver without the scaler). The 540p60 picture is the dvp_scaler's 2:1
// output from the sensor's full 1920x1080 readout, so the sensor mode
// alone no longer names the pipeline mode.
static int scaler540_loaded(void) {
    FILE *f = fopen("/sys/module/ar_cvisp/parameters/scaler540", "r");
    if (!f) return -1;
    int c = fgetc(f);
    fclose(f);
    return c == 'Y' || c == 'y' || c == '1' ? 1 :
           c == 'N' || c == 'n' || c == '0' ? 0 : -1;
}
// A driver without a mode parameter (nt99235) has one mode here: 1080p60.
static int sensor_mode(char *mode, size_t size) {
    char path[96];
    snprintf(path, sizeof(path), "/sys/module/%s/parameters/mode", camera_sensor_name());
    FILE *f = fopen(path, "r");
    int ok = f && fgets(mode, (int)size, f);
    if (f) fclose(f);
    if (ok) mode[strcspn(mode, "\r\n")] = 0;
    if (!f) {
        snprintf(path, sizeof(path), "/sys/module/%s", camera_sensor_name());
        if (access(path, F_OK) == 0) { snprintf(mode, size, "1080p60"); ok = 1; }
    }
    return ok ? 0 : -1;
}
int camera_pipeline_create(char sensor, short w, short h, char rate, int slices) {
    char p[128], want[16], want_sensor[16], cmd[64];
    (void)sensor; (void)slices;
    if (!((w == 1920 && h == 1080 && rate == 60) ||
          (w == 1280 && h == 720 && rate == 90) ||
          (w == 960 && h == 540 && rate == 60))) return -1;
    // 540p60 is a pipeline mode: sensor in its proven 1080p60 full
    // readout, CVISP scaler outputting 960x540 (ar9311-camera-load maps
    // the name) - or, with the bench Binned 544 toggle on, the sensor
    // binned 960x544 (544p60, scaler off, encoder crops 544 -> 540):
    // the height-alignment discriminator. Every other mode is the
    // sensor mode of the same name.
    // TEMPORARY debug540 variant overrides the Binned 544 toggle:
    // 1/2 scaler (2 also forces the binning_filter bit), 3 binned
    // 544, 4 width-lie (binned declared 1920x544), 5 ROW-BIN
    // (sensor rows binned only, 1920x540 full FOV, scaler halves
    // width). 0 is normal.
    const int dbg = w == 960 && h == 540 ? debug540_variant : 0;
    const int want_rowbin = dbg == 5;
    const int want_binned = w == 960 && h == 540 &&
        (dbg ? (dbg == 3 || dbg == 4) : binned544);
    const int want_scaler = w == 960 && h == 540 && !want_binned;
    if (dbg)
        printf("camera: debug540 variant %d at this 540p selection\n", dbg);
    if (want_rowbin) snprintf(want, sizeof(want), "rowbin540p60");
    else if (want_binned) snprintf(want, sizeof(want), "544p60");
    else snprintf(want, sizeof(want), "%dp%d", h, rate);
    snprintf(want_sensor, sizeof(want_sensor), "%s",
             want_rowbin ? "540p60" : want_scaler ? "1080p60" : want);
    if (sensor_mode(loaded_mode, sizeof(loaded_mode))) loaded_mode[0] = 0;
    if (strcmp(loaded_mode, want_sensor) ||
        scaler540_loaded() != want_scaler) {
        printf("camera: pipeline mode -> %s (sensor %s scaler540=%d; loaded %s scaler540=%d), reloading the camera drivers\n",
               want, want_sensor, want_scaler,
               loaded_mode[0] ? loaded_mode : "?", scaler540_loaded());
        fflush(stdout);  // stage marker before the reload script's own logs
        snprintf(cmd, sizeof(cmd), "ar9311-camera-load %s", want);
        if (system(cmd) != 0 || sensor_mode(loaded_mode, sizeof(loaded_mode)) ||
            strcmp(loaded_mode, want_sensor) ||
            scaler540_loaded() != want_scaler) {
            fprintf(stderr, "camera: could not load pipeline mode %s (sensor %s scaler540=%d)\n",
                    want, loaded_mode[0] ? loaded_mode : "?",
                    scaler540_loaded());
            return -1;
        }
        image_apply_all();
    }
    // TEMPORARY debug540: width-lie params and the BIN GATE bit,
    // written before the encoder starts the pipeline, readbacks
    // logged. Every 540p create states them, so leaving a variant
    // (OFF + mode round-trip) restores the normal path exactly.
    if (w == 960 && h == 540) {
        debug540_write("/sys/module/ar_cvisp/parameters/scaler_ratio", debug540_pokes & 3);
        debug540_write("/sys/module/ar_cvisp/parameters/scaler_enable", (debug540_pokes >> 2) & 3);
        debug540_write("/sys/module/ar_cvisp/parameters/scaler_outgeom", (debug540_pokes >> 4) & 3);
        debug540_write("/sys/module/ar_isp/parameters/width_lie", dbg == 4);
        debug540_write("/sys/module/ar_cvisp/parameters/width_lie", dbg == 4);
        camera_binning_filter_apply(dbg == 2 ? 1 : binning_filter_wanted);
    }
    capture_w = w; capture_h = h;
    // The sensor subdevice node can lag the driver reload (async
    // registration) and its name convention on the real unit found 0
    // nodes while ml-aed saw the sensor (2026-12-10): retry briefly,
    // then proceed without it - timing/angle/VBLANK reads fail and
    // log, but video through ar-cvisp + the encoder must not stay
    // down because a subdevice node is missing. Those two are fatal.
    int tries = 0;
    while (tries < 50 && camera_sensor_probe()) { usleep(100000); tries++; }
    if (tries)
        printf("camera: sensor node appeared after %d00 ms of polling\n", tries);
    if (camera_sensor_probe()) {
        // Proven modes continue (video through ar-cvisp must not stay
        // down for a missing subdevice node). The scaler 540p is
        // unproven and its failure signature is exactly this: graph
        // incomplete, encoder waiting forever. Fail it here so the
        // caller falls back to 1080p at once instead of stalling.
        if (w == 960 && h == 540) {
            fprintf(stderr, "camera: sensor node missing in 540p60 after reload - "
                            "capture graph incomplete, failing the mode\n");
            return -1;
        }
        fprintf(stderr, "camera: sensor node missing after reload - continuing, "
                        "timing/angle/camera-lock unavailable until it appears\n");
    }
    return ar9311_node("ar-cvisp", p, sizeof(p)) ||
        ar9311_node("C&M Wave5 VPU encoder", p, sizeof(p)) ? -1 : 0;
}
void camera_pipeline_destroy(void) { }
void camera_system_deinit(void) { }
// Rotate 180 (the goggle's Camera > Rotate, angle 1): the sensor's mirror and
// flip, fpvOS sc231ai's V4L2 controls, which it applies at each stream start
// too. Its Bayer phase stays in all four (bench 2026-11-04).
void camera_set_sensor_angle(int angle) {
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) return;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { perror(path); return; }
    struct v4l2_ext_control c[2] = {
        { .id = V4L2_CID_HFLIP, .value = angle != 0 }, { .id = V4L2_CID_VFLIP, .value = angle != 0 },
    };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 2, .controls = c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs)) {
        if (angle) fprintf(stderr, "camera: rotation: %s has no mirror and flip controls here (%m)\n",
                           camera_sensor_name());
    } else {
        printf("camera: sensor at %d degrees\n", angle ? 180 : 0);
    }
    close(fd);
}
void camera_set_low_delay_lines(int lines) { (void)lines; }
int camera_sensor_type(void) { return 0; } // No verified stock protocol sensor ID
int camera_sensor_angle_tuning(void) { return 0; }
void camera_capture_size(int *w, int *h) { *w = capture_w; *h = capture_h; }
int camera_has_864p120(void) { return 0; }
int camera_has_864p144(void) { return 0; }
// 720p90: fpvOS sc231ai's 720 rows at 90 fps, where the driver has them (its
// mode parameter comes with them). The goggle then names its 1280x720@120
// request 720p90, the rate it runs at, not the Ascent's 720p100. Once seen,
// kept: another mode unloads the driver for a moment (ar9311-camera-load),
// and the info sent then would take the 720p modes off the goggle's menu.
int camera_has_720p90(void) {
    static int seen;
    if (!seen) {
        char path[96];
        snprintf(path, sizeof(path), "/sys/module/%s/parameters/mode", camera_sensor_name());
        seen = access(path, F_OK) == 0;
    }
    return seen;
}
// 540p60: the CVISP dvp_scaler's 2:1 output (960x540) from the sensor's
// full 1920x1080 readout - full field of view, readout 16.0 ms, the
// encoder coding the full capture width (crop_x 0). It replaces the
// centre-rows sensor mode (centre-quarter FOV, rejected) and the binned
// candidates before it (the ISP never starts on a 960-wide active line).
// Stock disassembly: the scaler template is already 2:1 (ratio
// 0x08000800, phase 0x3ffffc00, port out 960x540); fpvOS ar-cvisp's
// scaler540 parameter writes that output geometry explicitly. Whether
// the scaler ports feed the main planes is the bench discriminator
// (marked-buffer extent + FOV check); fail-fast to 1080p60 unchanged.
// Announced where the capture driver has the parameter and the sensor
// is the SC231AI (the mode the tuning was validated in; an NT99235 runs
// 1080p60 alone and is never offered 540p). Once seen, kept, as 720p90
// above: another mode unloads the drivers for a moment, and the info
// sent then would take the mode off the goggle's menu. Not seen is not
// latched - the drivers may not be loaded yet.
static void has540_why(const char *why) {
    static const char *last;
    if (why != last) {
        last = why;
        fprintf(stderr, "camera: 540p60 not announced: %s\n", why);
    }
}
int camera_has_540p60(void) {
    static int seen;
    if (seen) return 1;
    if (strcmp(camera_sensor_name(), "sc231ai")) {
        has540_why("sensor is not sc231ai");
        return 0;
    }
    if (access("/sys/module/ar_cvisp/parameters/scaler540", F_OK) != 0) {
        has540_why("ar-cvisp has no scaler540 parameter (capture driver not loaded, or pre-scaler)");
        return 0;
    }
    printf("camera: 540p60 available: CVISP scaler 2:1 from 1920x1080 (scaler540=%d now)\n",
           scaler540_loaded());
    seen = 1;
    return seen;
}

// The ISP binning_filter gate (KA_CMD_BINNING_FILTER, the ground's VIDEO
// > Binning Filter, default OFF): fpvOS ar-isp's binning_filter
// parameter, ISP 0x3c40 bit 0, applied live by the driver and
// re-applied at pipeline start. The vendor stage has no register image
// (template entry 71 empty), so the bit is the whole experiment - a
// separate A/B from the scaler output above. Logged with the driver's
// readback in the kernel log; here the write and its result.
// The bench binned-544 variant (KA_CMD_BINNED544, ground VIDEO >
// Binned 544, default OFF = the scaler path): read at the next
// 960x540@60 pipeline create, so toggling it mid-540p needs a mode
// round-trip (1080p, then 540p) to take effect. Logged on change and
// at create (the pipeline mode line names 544p60 vs 540p60).
void camera_binned544_set(int on) {
    if ((on = !!on) == binned544) return;
    binned544 = on;
    printf("camera: binned544 %s (next 540p selection loads %s)\n",
           on ? "on" : "off", on ? "sensor binned 960x544" : "CVISP scaler 960x540");
}

// TEMPORARY debug540 (KA_CMD_DEBUG540, ground VIDEO > 540 Debug and
// the Scaler Ratio/Enable/Out rows; REMOVE with the debug menu):
// variant applies at the next 540p selection (mode round-trip), pokes
// are written to ar-cvisp's scaler_* parameters at once with
// readbacks logged and take effect at the next configure. Defaults
// (variant 0, pokes 0) are the normal scaler path exactly.
static void debug540_write(const char *path, int value) {
    FILE *f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "camera: debug540 %s unwritable (%m)\n", path);
        return;
    }
    fprintf(f, "%d\n", value);
    if (fclose(f) != 0) {
        fprintf(stderr, "camera: debug540 %s write refused (%m)\n", path);
        return;
    }
    char v[8] = "?";
    f = fopen(path, "r");
    if (f) { if (!fgets(v, sizeof(v), f)) v[0] = '?', v[1] = 0; fclose(f); }
    v[strcspn(v, "\r\n")] = 0;
    printf("camera: debug540 %s = %d (reads %s)\n", path, value, v);
}
void camera_debug540_set(int variant, int pokes) {
    static const char *names[6] = {
        "OFF (normal)", "SCALER", "BIN GATE", "BINNED 544", "WIDTH-LIE", "ROW-BIN",
    };
    if (variant < 0 || variant > 5) variant = 0;
    debug540_variant = variant;
    debug540_pokes = pokes & 0x3f;
    printf("camera: debug540 variant %d %s (next 540p selection), pokes ratio %d enable %d outgeom %d\n",
           variant, names[variant], pokes & 3, (pokes >> 2) & 3, (pokes >> 4) & 3);
    debug540_write("/sys/module/ar_cvisp/parameters/scaler_ratio", pokes & 3);
    debug540_write("/sys/module/ar_cvisp/parameters/scaler_enable", (pokes >> 2) & 3);
    debug540_write("/sys/module/ar_cvisp/parameters/scaler_outgeom", (pokes >> 4) & 3);
}

void camera_binning_filter_set(int on) {
    binning_filter_wanted = !!on;
    camera_binning_filter_apply(on);
}
static void camera_binning_filter_apply(int on) {
    const char *path = "/sys/module/ar_isp/parameters/binning_filter";
    FILE *f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "camera: binning_filter %s: %s unwritable (%m)\n",
                on ? "on" : "off", path);
        return;
    }
    fprintf(f, "%d\n", on ? 1 : 0);
    if (fclose(f) != 0) {
        fprintf(stderr, "camera: binning_filter %s: write refused (%m)\n",
                on ? "on" : "off");
        return;
    }
    char v[8] = "?";
    f = fopen(path, "r");
    if (f) { if (!fgets(v, sizeof(v), f)) v[0] = '?', v[1] = 0; fclose(f); }
    v[strcspn(v, "\r\n")] = 0;
    printf("camera: binning_filter %s (parameter reads %s)\n",
           on ? "on" : "off", v);
}

// The Wave521C codec clock (KA_CMD_CODEC_CLOCK, VIDEO > Codec Clock,
// default 0 = bootloader rate): fpvOS wave5 codec_clock_mhz writes the
// sel/div of register 0x0a104018 directly (300=adc600/2, 400=fix400,
// 500=fix500, 600=adc600; vendor change_clock caps at 300 and never
// changes the mux). Live single RMW in the kernel, old/new/readback in
// dmesg. While raised, temperature is logged every 10 s (the adc
// thread's check) and 100 C reverts to 300 MHz, below the 110 C reboot.
static int codec_clock_mhz;
static int codec_clock_temp_ticks;
// Run 45 soak record: peak temperature and seconds spent raised
// since the clock was last set above 300, on the 10 s line - a
// codec-500 soak verdict from the log, not from sampling it. And a
// missing temperature reading while raised is said once: before it
// was silent, with the 100 C revert blind.
static int codec_clock_peak_x100;
static int codec_clock_raised_ticks;   // 500 ms adc ticks above 300
static int codec_clock_temp_blind;
void camera_codec_clock_set(int mhz) {
    // Run 33: 600 MHz gated out (device: noise then black picture
    // until changed back + restart); 500 MHz works. Clamp 600->500.
    if (mhz > 500) {
        printf("camera: codec clock %d MHz requested, 600 MHz gated out - clamped to 500 MHz\n", mhz);
        mhz = 500;
    }
    if (mhz != 0 && mhz != 300 && mhz != 400 && mhz != 500) {
        fprintf(stderr, "camera: codec clock %d MHz refused\n", mhz);
        return;
    }
    const char *path = "/sys/module/wave5/parameters/codec_clock_mhz";
    FILE *f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "camera: codec clock %d MHz: %s unwritable (%m)\n",
                mhz, path);
        return;
    }
    fprintf(f, "%d\n", mhz);
    if (fclose(f) != 0) {
        fprintf(stderr, "camera: codec clock %d MHz: write refused (%m)\n",
                mhz);
        return;
    }
    codec_clock_mhz = mhz;
    codec_clock_temp_ticks = 0;
    if (mhz != 300) {   // a fresh raise (or off): the soak restarts
        codec_clock_peak_x100 = 0;
        codec_clock_raised_ticks = 0;
    }
    codec_clock_temp_blind = 0;
    char v[16] = "?";
    f = fopen(path, "r");
    if (f) { if (!fgets(v, sizeof(v), f)) v[0] = '?', v[1] = 0; fclose(f); }
    v[strcspn(v, "\r\n")] = 0;
    printf("camera: codec clock %d MHz (parameter reads %s)\n", mhz, v);
}
void camera_codec_clock_temp_check(int temp_x100) {
    if (!codec_clock_mhz) return;
    if (temp_x100 == INT_MIN) {   // no reading: the revert is blind
        if (!codec_clock_temp_blind) {
            codec_clock_temp_blind = 1;
            printf("camera: codec clock %d MHz: SoC temperature unavailable - the 100 C revert is blind\n",
                   codec_clock_mhz);
        }
        return;
    }
    codec_clock_temp_blind = 0;
    if (temp_x100 > codec_clock_peak_x100) codec_clock_peak_x100 = temp_x100;
    if (codec_clock_mhz > 300) codec_clock_raised_ticks++;
    if (temp_x100 >= 10000 && codec_clock_mhz > 300) {
        printf("camera: codec clock %d MHz at %d.%02d C: reverting to 300 MHz (peak %d.%02d C after %d s raised)\n",
               codec_clock_mhz, temp_x100 / 100, temp_x100 % 100,
               codec_clock_peak_x100 / 100, codec_clock_peak_x100 % 100,
               codec_clock_raised_ticks / 2);
        camera_codec_clock_set(300);
        return;
    }
    if (++codec_clock_temp_ticks >= 20) {   // the adc thread ticks 500 ms
        codec_clock_temp_ticks = 0;
        printf("camera: codec clock %d MHz, SoC %d.%02d C (peak %d.%02d C, %d s raised)\n",
               codec_clock_mhz, temp_x100 / 100, temp_x100 % 100,
               codec_clock_peak_x100 / 100, codec_clock_peak_x100 % 100,
               codec_clock_raised_ticks / 2);
    }
}

// A line is the active width and the horizontal blanking at the pixel rate
// (SC231AI: 2240 / 151.2 MHz, 14.8 us in every mode - the 540p's
// blanking grows to keep the line that long), all read from the sensor's
// subdevice with the exposure the AE service last set.
static uint32_t frame_lines;   // rows + vertical blanking, as last read
static uint32_t frame_rows;    // rows, as last read (with frame_lines)

int ar9311_sensor_timing(uint32_t *line_ps, uint32_t *rows, uint32_t *exposure_lines) {
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) return -1;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0 };
    struct v4l2_ext_control c[4] = {
        { .id = V4L2_CID_PIXEL_RATE }, { .id = V4L2_CID_HBLANK }, { .id = V4L2_CID_EXPOSURE },
        { .id = V4L2_CID_VBLANK },
    };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 4, .controls = c };
    int ok = !ioctl(fd, VIDIOC_SUBDEV_G_FMT, &f) && !ioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) &&
             c[0].value64 > 0 && c[1].value >= 0 && c[2].value > 0 && f.format.height > 0;
    close(fd);
    if (!ok) return -1;
    *line_ps = (uint32_t)((f.format.width + (uint64_t)c[1].value) * 1000000000000ull / (uint64_t)c[0].value64);
    *rows = f.format.height;
    *exposure_lines = (uint32_t)c[2].value;
    frame_lines = f.format.height + (uint32_t)(c[3].value > 0 ? c[3].value : 0);
    frame_rows = f.format.height;
    return 0;
}

// The sensor's vertical blanking now, in lines; -1 when never read.
int ar9311_sensor_vblank(void)
{
    if (!frame_lines || !frame_rows) { return -1; }
    return (int)frame_lines - (int)frame_rows;
}

// Set the sensor's vertical blanking, in lines. The genlock/N3/camera-
// lock actuator: one line is ~14.8 us of frame period. The fpvOS sc231ai
// driver takes this while streaming (writable VBLANK, read back there);
// a driver without it (nt99235) refuses and the caller logs/faults.
// Ours with KA_SENSOR: the sensor the launcher found, as the timing read
// above.
int ar9311_sensor_set_vblank(int vblank)
{
    char path[128];
    if (vblank < 0 || ar9311_node(camera_sensor_name(), path, sizeof(path))) { return -1; }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { return -1; }
    struct v4l2_ext_control c = { .id = V4L2_CID_VBLANK, .value = vblank };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 1, .controls = &c };
    int rc = ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
    close(fd);
    return rc;
}

// The capture driver (fpvOS ar-cvisp) completes a buffer `depth` ticks after
// arming it and stamps it then. Measured (rows marked before each queue and
// timed as they were overwritten, 2026-11-04): at depth 1 the stamp comes as
// the frame starts landing - row 0 0.1 ms before it, row 1079 15.6 ms after,
// a row every 14.6 us; at depth 2 every row is in place, the last 1 ms before
// it. So row 0 is (depth - 1) frames and 0.1 ms before the stamp: 16.8 ms at
// 1080p60 with depth 2. (The time the ISP takes before a row lands is not in
// it: it is not measured, and short against a frame.)
uint32_t ar9311_capture_lag_us(void) {
    uint32_t line, rows, exp, depth = 0;
    FILE *f = fopen("/sys/module/ar_cvisp/parameters/depth", "r");
    if (f) { if (fscanf(f, "%u", &depth) != 1) depth = 0; fclose(f); }
    if (!depth || ar9311_sensor_timing(&line, &rows, &exp)) return 0;
    return (uint32_t)(((uint64_t)line * (depth - 1) * frame_lines + 500000) / 1000000) + 100;
}
// The sensor reading out the picture's rows, top to bottom: the line time
// above by the rows the subdevice reports - 16.0 ms at 1080p60, and in
// the scaler 540p60 too (the sensor still reads all 1080 rows; the
// downscale is downstream).
uint32_t camera_readout_us(void) {
    uint32_t line, rows, exp;
    return ar9311_sensor_timing(&line, &rows, &exp) ? 0 : (uint32_t)(((uint64_t)line * rows + 500000) / 1000000);
}

// Camera lock's actuator (camera/camlock.c): only the SC231AI's driver
// has a writable VBLANK. The NT99235's is read-only, so no lock there
// and camlock=1 is not advertised for it (ground/reports.c).
int camera_rate_settable(void) {
    return !strcmp(camera_sensor_name(), "sc231ai");
}

// Write the VBLANK for a frame period, clamped in lines to
// [nominal_vts/1.0135, nominal_vts + 60 us] (camlock_vblank_for).
// Defence
// in depth: the loop clamps the rate, this clamps the lines, the
// driver clamps its range and reads the write back.
int camera_set_frame_period_us(double period_us, int nominal_fps, int *vblank_out) {
    uint32_t line_ps, rows, exp;
    if (!camera_rate_settable() || nominal_fps <= 0) return -1;
    if (ar9311_sensor_timing(&line_ps, &rows, &exp)) return -1;
    const double line_us = (double)line_ps / 1e6;
    if (line_us <= 0) return -1;
    const int nominal_vts = (int)(1e6 / nominal_fps / line_us + 0.5);
    const int vblank = camlock_vblank_for(period_us, line_us, (int)rows, nominal_vts);
    if (vblank < 0) return -1;
    if (ar9311_sensor_set_vblank(vblank)) return -1;
    // Readback at this layer too: the timing read's VBLANK is the
    // driver's value, which its s_ctrl already verified in the sensor.
    if (ar9311_sensor_timing(&line_ps, &rows, &exp)) return -1;
    if (ar9311_sensor_vblank() != vblank) return -1;
    if (vblank_out) *vblank_out = vblank;
    return 0;
}

// Fresh VBLANK readback for the camlock log (run 47): ar9311_sensor_vblank
// alone is the last timing read's cache, so read the timing again first.
// The driver's value is the ctrl it verified in the sensor registers on
// write (sc231ai s_ctrl reads 0x320e/0x320f back while streaming); this
// proves the value still stands, not that a frame latched it - the
// capture phase on the same log line is that half.
int camera_vblank_readback(void) {
    uint32_t line_ps, rows, exp;
    if (!camera_rate_settable()) return -1;
    if (ar9311_sensor_timing(&line_ps, &rows, &exp)) return -1;
    return ar9311_sensor_vblank();
}
