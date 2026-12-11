// The stock-compatible air runtime: brings up the camera pipeline, then the
// radio, video, ground messages and flight controller link, in the order
// the stock air app does, and runs until asked to stop.

#include "app/app.h"
#include "video/video.h"
#include "camera/image.h"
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

// The sensor's mode for a rate: its 60 and 50 fps modes (both sensors have 50, 60 and 100) when asked for
// exactly those, its 100 fps mode otherwise (the encoder drops the rest). Ours: 120, a window,
// only for 864p120, and 144, the OS02K10's window, only for 864p144 (app_ch0_remap).
// A new output size or rate: tear the whole pipeline down and bring it up
// again at the new output size and rate, with the sensor turned for angle.
// The encoder has to be stopped first (video_send_stop).
//
// One restart at a time: the ground's threads ask for a mode here, and so
// does the video read loop when the binned 540p falls back (below) - two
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
        // The binned 960x540@60 is the one mode whose front end is
        // unproven (960-wide lines into the VIF): a pipeline that cannot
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
    image_restart(sf, angle);
    puts("app: new output size, done");
    pthread_mutex_unlock(&res_mtx);
    return 0;
}

// The binned mode failed where the pipeline could not see it: the encoder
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

int app_run(volatile sig_atomic_t *keep_running) {
    printf("app: kestrel-air %s\n", KA_VERSION);
    settings_log();
    if (model_init(BOARD_TYPE_FILE)) {
        // air/start.sh only starts kestrel-air on a Lite or Lite+. Exit 0: no reboot.
        fprintf(stderr, "app: not an air unit kestrel-air runs on\n");
        return 0;
    }
    board_leds_boot();
    if (cfg_load()) printf("app: no %s, wrote the defaults\n", CFG_PATH);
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

    // VI/ISP/VPSS with the sensor turned as configured, the
    // tuning bin and the image settings. The encoder waits for the ground.
    camera_set_sensor_angle(angle);
    camera_set_low_delay_lines(video_low_delay_lines());
    if (camera_pipeline_create(0, w, h, (char)sf, 0)) {
#ifdef KA_PLATFORM_AR9311
        // A stored binned 960x540@60 the pipeline cannot be made in: the
        // fallback stores 1080p60, so the next boot starts there too
        // instead of failing in 540p again. Only its failure is fatal,
        // as any other mode's is.
        if (w == 960 && h == 540 && !app_fallback_1080("pipeline at boot")) {
            w = 1920; h = 1080; f = 60; sf = platform_sensor_fps(f);
        } else
#endif
        {
            fprintf(stderr, "app: camera pipeline failed\n");
            return 1;
        }
    }
    sensor_devinfo();
    video_set_format(w, h, f, sf);
    if (image_start(sf, angle)) {
        camera_pipeline_destroy();
        camera_system_deinit();
        return 1;
    }
    image_apply_all();

    platform_record_init();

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
    // with the LEDs saying so, as stock does.
    radio_hooks hooks = { video_set_bitrate, video_tgt_fps, flying };
    if (radio_start(&hooks)) {
        fprintf(stderr, "app: radio setup failed\n");
        radio_init_failed = 1;
    } else {
        video_start();
        ground_start();
    }
    if (platform_fc_device()) fc_start(platform_fc_device());
    board_start();
    if (!radio_init_failed) ready(1);

    while (*keep_running) usleep(100000);

    ready(0);
    printf("app: stop streaming\n");
    video_stop();
    imu_stop();
    image_pause();
    camera_pipeline_destroy();
    camera_system_deinit();
    return 0;
}
