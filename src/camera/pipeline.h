#pragma once
#include <stdint.h>

// Camera backend selected by BACKEND at build time. Device wiring and module
// loading belong to the OS; only the HiSilicon backend links MPI libraries.

int  camera_pipeline_create(char sensor, short width, short height, char framerate, int slice_count);
void camera_pipeline_destroy(void);
void camera_system_deinit(void);
void camera_set_sensor_angle(int angle);      // before camera_pipeline_create
void camera_set_low_delay_lines(int lines);   // VPSS -> encoder, before camera_pipeline_create

// The image sensor found at the last camera_pipeline_create (the CV2004 before the first one).
const char *camera_sensor_name(void);         // "cv2004", "os02k10": also the tuning bins' names
int  camera_sensor_type(void);                // the type the stock app reports to the ground
int  camera_sensor_angle_tuning(void);        // the tuning bins' names carry the orientation
// Ours: the sensor's output now (1920x1080, or 1536x864 at 120 fps), and
// whether the camera does 864p120 (its 1536x864 window at 120 fps).
void camera_capture_size(int *w, int *h);
int  camera_has_864p120(void);
int  camera_has_720p90(void);                 // ours: 720p at 90 fps (the P1's SC231AI rows), not 100
int  camera_has_540p60(void);                 // ours: 960x540 at 60 fps (the P1's SC231AI at 1080p60, CVISP scaler 2:1 out)
void camera_binning_filter_set(int on);       // ours: the ISP binning_filter gate (KA_CMD_BINNING_FILTER); off at every start
void camera_codec_clock_set(int mhz);         // ours: Wave521C codec clock MHz (KA_CMD_CODEC_CLOCK); 0 = bootloader rate
void camera_codec_clock_temp_check(int temp_x100); // temp log + 100 C revert while raised
void camera_binned544_set(int on);            // ours: bench binned 960x544 at next 540p selection (KA_CMD_BINNED544); off = scaler
void camera_debug540_set(int variant, int pokes); // TEMPORARY debug540 variant+pokes (KA_CMD_DEBUG540); 0 = normal
int  camera_has_864p144(void);                // ours: and 864p144 (the OS02K10's 1536x864 window at 144 fps)
int  camera_sensor_probe(void);               // ours: find the sensor before the first pipeline
uint32_t camera_readout_us(void);             // ours: the sensor's readout of the picture's rows, us
// Ours: camera lock's actuator (camera/camlock.c). rate_settable: this
// sensor's frame length can be written while streaming (the P1's SC231AI
// through fpvOS's writable-VBLANK driver; the NT99235 and the HiSilicon
// sensors cannot). set_frame_period_us writes the VBLANK for a frame
// period, clamped to [nominal/1.0135, nominal + 60 us] in lines and
// read back by the driver; *vblank_out (where
// given) is the VBLANK written. 0 when written, -1 when refused.
int camera_rate_settable(void);
int camera_set_frame_period_us(double period_us, int nominal_fps, int *vblank_out);
// Ours (run 47): the sensor's VBLANK read fresh from its driver now, lines;
// -1 where it cannot be read. Log-only proof for camera lock: the value
// the lock last wrote is its intent, this is what the sensor reports.
int camera_vblank_readback(void);
