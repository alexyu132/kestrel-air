// The stock-compatible air runtime: brings up the camera pipeline, then the
// radio, video, ground messages and flight controller link, in the order
// the stock air app does, and runs until asked to stop. Ours: the board (the
// pairing key, the LEDs) comes first, and a camera that fails leaves the unit
// running without video, the radio up to pair, the camera retried.

#include "app/app.h"
#include "video/video.h"
#include "camera/image.h"
#include "camera/camlock.h"
#include "imu/imu.h"
#include "ground/ground.h"
#include "unit/board.h"
#include "unit/model.h"
#include "unit/fc.h"
#include "platform/platform.h"

#include <fcntl.h>
#include <errno.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

#include "camera/pipeline.h"
#include "common/clock.h"
#include "radio/radio.h"
#include "app/config.h"
#include "app/settings.h"
#include "app/state.h"

#include <pthread.h>

/* Optional OS readiness marker: camera initialization and radio startup have
 * completed. It does not claim an RF link or a frame has been transmitted. */
static void ready(int available) {
    const char *path = getenv("KA_READY_FILE");
    if (!path || !*path) return;
    if (!available) { unlink(path); return; }
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) { perror("app readiness"); return; }
    char text[32];
    int n = snprintf(text, sizeof(text), "%ld\n", (long)getpid());
    if (write(fd, text, n) != n) { perror("app readiness"); unlink(path); }
    close(fd);
}

static int flying(void) { return fc_flying(); }

// The radio's hooks into the encoder, which exists only with a camera.
static void set_bitrate(int kbps) { if (!atomic_load(&shared.camera_failed)) video_set_bitrate(kbps); }
static int tgt_fps(void) { return atomic_load(&shared.camera_failed) ? 0 : video_tgt_fps(); }

// /tmp/devinfo2.txt, as stock writes it once the sensor has answered.
static void sensor_devinfo(void) {
    char cmd[80];
    snprintf(cmd, sizeof(cmd), "echo \"sensor_name=%s\n\" > /tmp/devinfo2.txt", camera_sensor_name());
    if (system(cmd) != 0) { /* as stock */ }
}

// Output sizes: the sensors run 1080p, 720p and 1440p requests at
// up to 100 fps; anything else passes through, at up to 100 fps too. Ours:
// 864p120 (1536x864 at 120, KA_FEAT_864P120) and 864p144 (at 144, the info's
// 864p144=1) where the camera has them.
void app_ch0_remap(int *w, int *h, int *fps) { platform_format(w, h, fps); }

// VI/ISP/VPSS with the sensor turned as configured, the tuning bin and the
// image settings; the encoder waits for the ground. Torn down again if any of
// it fails, so it can be tried again.
#define CAMERA_RETRY_S 30
static int camera_up(int w, int h, int f, int sf, int angle) {
    camera_set_sensor_angle(angle);
    camera_set_low_delay_lines(video_low_delay_lines());
    if (camera_pipeline_create(0, w, h, (char)sf, 0)) {
        fprintf(stderr, "app: camera pipeline failed\n");
        camera_pipeline_destroy();
        camera_system_deinit();
        return -1;
    }
    sensor_devinfo();
    video_set_format(w, h, f, sf);
    if (image_start(sf, angle)) {
        camera_pipeline_destroy();
        camera_system_deinit();
        return -1;
    }
    image_apply_all();
    platform_record_init();
    return 0;
}

// The sensor's mode for a rate: its 60 and 50 fps modes (both sensors have 50, 60 and 100) when asked for
// exactly those, its 100 fps mode otherwise (the encoder drops the rest). Ours: 120, a window,
// only for 864p120, and 144, the OS02K10's window, only for 864p144 (app_ch0_remap).
// A new output size or rate: tear the whole pipeline down and bring it up
// again at the new output size and rate, with the sensor turned for angle.
// The encoder has to be stopped first (video_send_stop).
//
// One restart at a time: the ground's threads ask for a mode here, and so
// does the video read loop when the scaler 540p falls back (below) - two
// driver reloads at once would leave the sensor in neither mode.
static pthread_mutex_t res_mtx = PTHREAD_MUTEX_INITIALIZER;
static int pipeline_up(int w, int h, int sf, int angle) {
    image_pause();
    camera_pipeline_destroy();
    camera_system_deinit();
    camera_set_sensor_angle(angle);
    camera_set_low_delay_lines(video_low_delay_lines());
    return camera_pipeline_create(0, w, h, (char)sf, 0);
}
int app_set_sensor_res(int *w, int *h, int *fps, int angle) {
    pthread_mutex_lock(&res_mtx);
    printf("app: new output %dx%d@%d, angle %d\n", *w, *h, *fps, angle);
    int sf = platform_sensor_fps(*fps);
    if (pipeline_up(*w, *h, sf, angle)) {
#ifdef KA_PLATFORM_AR9311
        // The scaler 960x540@60 is the one mode whose front end is
        // unproven at 540 rows: a pipeline that cannot
        // be made in it - an old driver refusing the reload, a node that
        // never comes back - is not fatal. Back to 1080p60, in w/h/fps
        // too, so the caller stores and the goggle is told the mode that
        // runs, not the one that was asked for.
        if (*w == 960 && *h == 540) {
            fprintf(stderr, "app: 960x540@60 pipeline failed - falling back to 1920x1080@60\n");
            *w = 1920; *h = 1080; *fps = 60; sf = platform_sensor_fps(60);
            if (!pipeline_up(*w, *h, sf, angle)) goto up;
            fprintf(stderr, "app: the 1920x1080@60 fallback pipeline failed too\n");
            // The format the read loop retries as, and the stored mode:
            // 1080p60, whatever state the drivers were left in.
            video_set_format(*w, *h, *fps, sf);
            pthread_mutex_unlock(&res_mtx);
            return -1;
        }
#endif
        fprintf(stderr, "app: camera pipeline restart failed\n");
        pthread_mutex_unlock(&res_mtx);
        return -1;
    }
#ifdef KA_PLATFORM_AR9311
up:
#endif
    video_set_format(*w, *h, *fps, sf);
    camlock_nominal_fps(sf);   // the new pipeline runs its mode's rate
    image_restart(sf, angle);
    puts("app: new output size, done");
    pthread_mutex_unlock(&res_mtx);
    return 0;
}

// The scaler 540p mode failed where the pipeline could not see it: the encoder
// channel would not be made in it, or no frames came from it (the read
// loop's word, video/video.c). The same fallback as above, from wherever
// the failure was found: 1080p60 running, stored, and sent to the ground
// again so its menu shows the mode that runs. The encoder is already down
// (its cleanup, or never made); the read loop makes the next channel in
// the format this leaves behind.
int app_fallback_1080(const char *why) {
    fprintf(stderr, "app: 960x540@60 failed (%s) - falling back to 1920x1080@60\n", why);
    int w = 1920, h = 1080, f = 60;
    int r = app_set_sensor_res(&w, &h, &f, cfg_get("angle", 0));
    cfg_set("ch0_width", w);
    cfg_set("ch0_height", h);
    cfg_set("ch0_fps", f);
    cfg_save();
    shared.cam_flag = 1;
    return r;
}

// One camera bring-up at boot or on the retry below. Ours with the scaler 540p
// mode: a 960x540@60 that cannot be made falls back to 1080p60 here, once,
// stored - and w/h/f/sf say 1080p60 from then on, so the 30 s retry tries
// 1080p60 alone and never re-asks for the 540p the fallback just gave up
// on (a driver reload every 30 s, and a mode the stored config no longer
// names if it ever came up). The fallback's pipeline is already up when
// it succeeds; what camera_up would have done after its own is finished
// here. Ground and video are not started yet on either path, so nothing
// else can ask for a mode while this runs.
static int camera_try(int *w, int *h, int *f, int *sf, int angle, const char *why) {
    if (!camera_up(*w, *h, *f, *sf, angle)) return 0;
#ifdef KA_PLATFORM_AR9311
    if (*w == 960 && *h == 540) {
        int r = app_fallback_1080(why);
        *w = 1920; *h = 1080; *f = 60; *sf = platform_sensor_fps(60);
        if (r) return -1;
        sensor_devinfo();
        video_set_format(*w, *h, *f, *sf);
        if (image_start(*sf, angle)) {
            camera_pipeline_destroy();
            camera_system_deinit();
            return -1;
        }
        image_apply_all();
        platform_record_init();
        return 0;
    }
#else
    (void)why;
#endif
    return -1;
}

int app_run(volatile sig_atomic_t *keep_running) {
    const uint64_t boot_start_ms = mono_ms();
    printf("app: kestrel-air %s\n", KA_VERSION);
    settings_log();
    if (model_init(BOARD_TYPE_FILE)) {
        // air/start.sh only starts kestrel-air on a Lite or Lite+. Exit 0: no reboot.
        fprintf(stderr, "app: not an air unit kestrel-air runs on\n");
        return 0;
    }
    board_leds_boot();
    if (cfg_load() == -1) printf("app: no %s, wrote the defaults\n", CFG_PATH);
    platform_sensor_boot();
    // Ours: the sensor before the first pipeline, so that a stored 864p120 is
    // run the way this sensor runs it (the pipeline fails on an unknown one).
    camera_sensor_probe();
    int w = cfg_get("ch0_width", 1920), h = cfg_get("ch0_height", 1080), f = cfg_get("ch0_fps", 120);
    int angle = cfg_get("angle", 0);
    app_ch0_remap(&w, &h, &f);
    // A backend with one mode stores it, so that the goggle is told the mode
    // that runs. The others keep the request and clamp it again at each start:
    // a 1080p120 request stays 120, an 864p144 one stays for a camera that has it.
    if (platform_fixed_format()) { cfg_set("ch0_width", w); cfg_set("ch0_height", h); cfg_set("ch0_fps", f); }
    int sf = platform_sensor_fps(f);

    // Ours: the key, the LEDs and the debug port before anything that can
    // fail, so the unit pairs and shows what is wrong whatever comes next.
    board_start();

    int camera = camera_try(&w, &h, &f, &sf, angle, "camera at boot") == 0;
    // Boot/link-up timing (run 45, log only): the air log carries no
    // timestamps, so the camera and radio chunks are said in ms.
    printf("app: boot: camera %s +%llums since app start\n", camera ? "up" : "failed",
           (unsigned long long)(mono_ms() - boot_start_ms));
    camlock_nominal_fps(sf);   // the mode running now, for camera lock
    if (!camera) {
        atomic_store(&shared.camera_failed, 1);
        fprintf(stderr, "app: camera failed: no video; the radio and the pair key still run, the camera tried again every %d s\n",
                CAMERA_RETRY_S);
    }

    // Ours, not stock's: wake the IMU. Without it the video simply carries no SEI.
    // IMU data (--imu), from where this board has it: the camera's own IMU (cam-imu, the
    // Lite), else the flight controller's, polled over MSP (fc-imu, the Lite+ and the P1).
    // A camera IMU that does not answer falls back to the flight controller's. None
    // without a flight controller link (a P1 kernel without its UART): nothing to poll.
    if (imu_dev && !model_cam_imu()) {
        imu_dev = NULL;
        fc_imu = platform_fc_device() != NULL;
        if (fc_imu) printf("app: IMU data from the flight controller (%s: no IMU on the camera)\n", model_name());
        else printf("app: no IMU data (%s: no IMU on the camera, no flight controller link)\n", model_name());
    } else if (imu_dev && imu_start(imu_dev)) {
        imu_dev = NULL;
        fc_imu = platform_fc_device() != NULL;
        puts(fc_imu ? "app: the camera's IMU does not answer: IMU data from the flight controller instead"
                    : "app: the camera's IMU does not answer, and no flight controller link: no IMU data");
    }

    // The radio. A radio that will not come up leaves the unit running,
    // with the LEDs saying so, as stock does. Video and the ground's messages
    // wait for a camera.
    radio_hooks hooks = { set_bitrate, tgt_fps, flying };
    if (radio_start(&hooks)) {
        fprintf(stderr, "app: radio setup failed\n");
        radio_init_failed = 1;
    } else if (camera) {
        video_start();
        ground_start();
    }
    if (platform_fc_device()) fc_start(platform_fc_device());
    printf("app: boot: radio %s, streaming %s +%llums since app start\n",
           radio_init_failed ? "failed" : "up",
           !radio_init_failed && camera ? "started" : "not started",
           (unsigned long long)(mono_ms() - boot_start_ms));
    if (!radio_init_failed && camera) ready(1);

    int camera_retries = 0;
    for (int waited = 0; *keep_running; waited++) {
        usleep(100000);
        // Without a camera: try it again now and then, never while pairing.
        if (camera || waited < CAMERA_RETRY_S * 10 || board_pairing()) continue;
        waited = 0;
        // Run 54: a failing retry was silent between pipeline lines,
        // so a camera that never comes back read as a unit doing
        // nothing. Count them; the 30 s cadence is unchanged.
        if (camera_try(&w, &h, &f, &sf, angle, "camera retry")) {
            fprintf(stderr, "app: camera retry %d failed - again in %d s "
                            "(radio and pair key still run)\n",
                    ++camera_retries, CAMERA_RETRY_S);
            continue;
        }
        camera = 1;
        atomic_store(&shared.camera_failed, 0);
        puts("app: camera up");
        if (!radio_init_failed) {
            video_start();
            ground_start();
            ready(1);
        }
    }

    ready(0);
    printf("app: stop streaming\n");
    if (camera) video_stop();
    imu_stop();
    if (camera) {
        image_pause();
        camera_pipeline_destroy();
        camera_system_deinit();
    }
    return 0;
}
