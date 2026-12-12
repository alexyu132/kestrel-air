// The video path: the encoder channel, the packets around each slice, the
// local ring and the sender to the radio (see video.c).
#pragma once
#include <stdint.h>

int  video_start(void);                  // the video read and send threads
void video_stop(void);
void video_link(int up);                 // radio link events mark the send path busy
extern int video_verbose;                // --bb-verbose
extern int video_window;                 // --bb-window: unacknowledged video writes allowed
extern volatile int video_stream_flag;   // 1 got a packet, 0 a 50 ms wait came up empty
void video_set_bitrate(int kbps);
void video_scale_bitrate(int num, int den);
void video_enable_idr(int enable);
int video_tune_armed(void);  // /tmp/ka-tune armed=1: the FC taken as armed (bench)
int video_tune_pwr(void);    // /tmp/ka-tune pwr=N: TX power N dBm (13..26) while armed, -1 none
int video_tune_pathb(void);  // /tmp/ka-tune pathb=0: the second TX path off while armed
int  video_kbps(void);      // the encoder's bitrate now
int  video_tgt_fps(void);
int  video_send_start(void);
int  video_send_stop(void);
void video_set_format(int w, int h, int fps, int sensor_fps);
int  video_low_delay_lines(void);        // for camera_set_low_delay_lines
// Strips (KA_CMD_STRIPS): the strips a picture is to be encoded in (0 or 1:
// whole pictures), taken at the next channel; how many it is in now and the
// most this backend encodes (1: none).
void video_set_strips(int n);
void video_set_early_strip_frac(int frac);   // KA_CMD_EARLY_STRIP_FRAC: the early-strip fraction,
// per mille (0: off, else 400..950; a 540p floor may raise the
// effective value, logged); a change takes effect at the next picture
void video_set_ring_cap(int ms);   // KA_CMD_RING_CAP: the packet ring's age cap, ms
// (0: off, today's depth-only bound; else 4 or 8); live, from the next slice
int  video_ring_cap_ms(void);      // the cap now, for the 5 s timing lines
void video_race_set(int rung);     // KA_CMD_RACE: rung 0/1/2, 0xff off (manual restored)
int  video_race_rung(void);        // the rung now, -1 off (5 s lines)
int  video_race_trim(void);        // air-local guard trim, permille (1000 none)
int  video_race_focus(void);       // race forces focus QP (R1/R2)
int  video_send_window(void);      // unacknowledged video writes allowed: --bb-window,
// raised to 4 while Ring Cap is on (write_nowait under the same toggle)
void video_strips_link(int up);          // the link lost / found: strips the next ground's to ask for
void video_strips_kestrel_ground(void);  // a kestrel-gnd's command came: time for its strips ask
void video_strips(int *now, int *max);

// What this air app can do (KA_FEAT_* in protocol/kestrel_air.h), announced
// in the version message and every slice header.
uint8_t video_features(void);
