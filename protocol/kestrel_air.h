// kestrel_air.h - what kestrel-air puts on the radio for the ground to read:
// the video packet around each slice, and what is ours in it and in the
// messages. The stock air app's layout (reverse-engineered) with kestrel-air's
// additions in bytes the stock app sends as zero. Plain C, no dependencies, so
// a ground (kestrel-gnd) can take this file as it is.
#ifndef KESTREL_AIR_PROTOCOL_H
#define KESTREL_AIR_PROTOCOL_H

#include <stdint.h>

// ---- version and features ---------------------------------------------------
// The version message (ground message 0x04) and every slice header carry the
// tag, the protocol number and the feature bits. A stock air app sends zeros
// there, which is how a ground tells the two apart.
#define KA_PROTOCOL 1
#define KA_TAG      0x4B   // 'K'

#define KA_FEAT_LATINFO       0x01   // header bytes 35..41: the air-side times
#define KA_FEAT_INTRA_REFRESH 0x02   // intra refresh: keyframes only when asked for
#define KA_FEAT_CAM_IMU       0x04   // the camera's own IMU: its samples ride in the video as SEI
#define KA_FEAT_APCLOCK       0x08   // header 26..29 + 2: the radio clock at encoder out, 1/256 ms
#define KA_FEAT_MAXBW         0x10   // takes the ground's bandwidth cap (KA_CMD_MAX_BW)
#define KA_FEAT_FC_IMU        0x20   // the flight controller's IMU instead: MSP_RAW_IMU polled 20 a
                                     // second, its responses relayed to the ground as all others
#define KA_FEAT_864P120       0x40   // 864p120: asked for 1536x864 at 120 (SET_CHN_RES), the camera
                                     // runs a 1536x864 window of its sensor at 120 fps
#define KA_FEAT_PWRLVL        0x80   // TX power (ground command 0x22) takes 150, 200 and 316 mW and
                                     // their AUTO (N + 1: 151, 201, 317) besides stock's 25, 100,
                                     // 500 and AUTO 101, 501: AUTO's top can be set under 500 mW

// Version message: payload byte offsets of what is ours.
#define KA_VER_TAG0   1   // 'K'
#define KA_VER_TAG1   2   // 'A'
#define KA_VER_PROTO  3
#define KA_VER_FEAT   4

// ---- air -> ground messages that are ours -----------------------------------
// What the air unit is and runs, sent after each version message: text,
// "key=value" lines, '\n' after each. Keys: app (kestrel-air), ver (its
// version), os (the fpvOS image), radio (ar_libre), kernel, stock (the stock
// firmware under it, APP_VERSION), board (stock's board type), model, sensor,
// hw (the board-ID version, as in the version message), readout (us: the
// sensor's readout of the picture's rows in the mode running now), exposure
// (us: each row's, as AE has it now), 864p144=1 (it has that mode), 720p90=1
// (it has 1280x720@90; a 1280x720@120 request runs it too), pwr400=1
// (TX power takes 400 mW and its AUTO, 401: a board that goes to 25 dBm),
// strips=N/M (it encodes up to M strips, N now: KA_CMD_STRIPS), cam_ctrl (the camera settings it applies,
// of rotate,scene,ev,wb,wb_lock,sat,contrast,sharpness,3dnr,focus: a ground
// offers only those, and White Balance's Lock current only where listed),
// modes (the live view's sizes and rates it runs, as SET_CHN_RES asks for them:
// "WxH@fps" comma-separated, where not the stock four - 1280x720 and 1920x1080
// at 60 and 120 - and the 864p ones its features say; a ground offers only
// those, and asks for one of them in place of another), run (a number new
// each time kestrel-air starts: a ground sends its settings again when it
// changes). A key may be missing; a ground that does not know one skips it.
#define KA_MSG_INFO 0x50
// The radio's TDD frame on the radio clock, once a second while known
// (radio/frameclock.c): u8 a generation (new each time the frame's edges are
// counted again), u32 LE the frame (us x 256, whole 0.64 us ticks), u32 LE the
// radio clock (us x 256, modulo the frame) where its video part ends, u8 the
// radio frames a picture would take under a frame lock (0: none here). The
// slices' radio-clock stamps are then on the frame's edges, to some 10-20 us;
// a ground that finds the same edges on its own radio reads the same clock.
#define KA_MSG_FRAME 0x51

// ---- ground -> air commands that are ours ------------------------------------
#define KA_CMD_MAX_KBPS 0x40   // u32 LE: video bitrate cap in kbps, 0 = none
#define KA_CMD_MAX_BW   0x41   // u8: video link bandwidth cap in MHz (20, or 40/0 = none)
#define KA_CMD_LOGS     0x42   // u8: the goggle's Debug Info; ignored (the air keeps no logs on its flash)
#define KA_CMD_MAX_EXP  0x43   // u32 LE: the auto exposure's longest exposure in us, 0 = none
                               // (the camera's own); an air unit that takes it says maxexp=1
                               // in its info (KA_MSG_INFO)
#define KA_CMD_STRIPS   0x44   // u8: strips a picture is encoded in (KA_SLICE_STRIP), 0 or 1:
                               // whole pictures; an air unit that has them says strips=N/M in
                               // its info, and goes back to whole pictures when the link drops
#define KA_CMD_ANTIFLICKER 0x45 // u8: the mains frequency the auto exposure avoids banding
                               // under, 50 or 60 (Hz), 0 = none; an air unit that takes it says
                               // antiflicker=1 in its info. An exposure longer than a mains
                               // half-period (10 ms, 8.33 ms) is shortened to whole ones, the
                               // gain making up the rest; a shorter one is left as it is
#define KA_CMD_EARLY_STRIP_FRAC 0x46 // u32 LE: the early-strip fraction, per mille (0: off,
                               // else 550..850, default 650): how far into each strip the
                               // encoder starts on it. An air unit that takes it says
                               // earlyfrac=1 in its info (KA_MSG_INFO); a change takes
                               // effect at the next picture (the encoder channel is
                               // recreated, as a Strips change is).
#define KA_CMD_GENLOCK  0x47   // s32 LE: genlock phase error, us; + = the air camera's frame
                               // starts late relative to the ground panel's vblank. The air
                               // trims its sensor VBLANK (rate only, never a phase step) to
                               // close it. An air unit that takes it says genlock=1 in its
                               // info (KA_MSG_INFO). See DESIGN.md section 3. 0x47, not
                               // 0x45: upstream's Anti-Flicker took 0x45 (KA_CMD_ANTIFLICKER),
                               // and ours was there first only in our fork.
#define KA_CMD_TDD_PHASE 0x48  // u8: N3 on (1) or off (0): trim the camera's VBLANK so the
                               // last strip of a picture leaves the encoder just before a
                               // TDD video slot opens. An air unit that takes it says
                               // tddphase=1 in its info (KA_MSG_INFO). 0x48 is the next
                               // free command (0x40..0x47 are taken).
#define KA_CMD_RING_CAP 0x49   // u32 LE: Ring Cap, the age bound on the air unit's packet
                               // ring in ms (0: off, the default and today's depth-only
                               // bound; else 4 or 8). Past the cap the encoder's input
                               // pauses until the ring drains, and a picture whose head
                               // slice is over 25 ms old is dropped whole. An air unit
                               // that takes it says ringcap=1 in its info (KA_MSG_INFO);
                               // it starts off at every start, so a ground that never
                               // sends it leaves today's behaviour. 0x49 is the next free
                               // command (0x40..0x48 are taken).
#define KA_CMD_LINK_PROFILE 0x4a // u8: the ground's Link Profile (0 LOW LATENCY,
                               // 1 BALANCED, 2 QUALITY), for this unit's radio:
                               // kestrel-air switches its Open8030 radio to the
                               // same-numbered profile in its config (request
                               // 0x0c5a0038), where only the resend cap differs -
                               // LOW LATENCY bounds a broadcast stall at 2 TDD
                               // frames (off 4), the others are uncapped stock.
                               // An air unit that takes it says retxcap=1 in its
                               // info (KA_MSG_INFO; only with an Open8030 radio);
                               // its radio starts on BALANCED at every start, so
                               // a ground that never sends it leaves today's
                               // behaviour. 0x4a is the next free command
                               // (0x40..0x49 are taken).
#define KA_CMD_CAM_LOCK 0x4b // u8 enable, u32 LE period_q8 (a frame of the ground's
                               // screen grid, us x 256), u32 LE anchor_low (the low
                               // 32 bits of a capture time on that grid, us on the
                               // air clock): camera lock - the air unit holds its
                               // captures on the grid by trimming the sensor's frame
                               // length (VBLANK), at most ten writes a second, and
                               // restores the nominal rate after 30 s of silence or
                               // on link loss. An air unit that takes it says
                               // camlock=1 in its info (KA_MSG_INFO; the SC231AI
                               // only, whose driver has a writable VBLANK); it
                               // starts off at every start, so a ground that never
                               // sends it leaves today's behaviour. 0x4b is the next
                               // free command (0x40..0x4a are taken; upstream's
                               // camera lock is 0x46, our Early Strip).

#define KA_CMD_BINNING_FILTER 0x4d // u8 on (1) or off (0): the ISP's
                               // binning_filter gate (ISP 0x3c40 bit 0,
                               // fpvOS ar-isp binning_filter parameter).
                               // The vendor stage has no register image
                               // (template entry 71 empty), so the bit is
                               // the whole experiment; it starts off at
                               // every start and only the ground's saved
                               // VIDEO > Binning Filter setting turns it
                               // on. An air unit that takes it says
                               // binningfilter=1 in its info (the P1's
                               // SC231AI only). Separate A/B from the
                               // CVISP scaler 540p output, never a
                               // default. 0x4d is the next free command
                               // (0x40..0x4c are taken).
#define KA_CMD_BINNED544 0x4e // u8 on (1) or off (0): the bench binned
                               // 960x544 variant of the 540p mode. OFF
                               // (default, every start) is the CVISP
                               // scaler 960x540 from 1920x1080. ON: the
                               // next 960x540@60 pipeline instead loads
                               // the sensor binned 960x544 (544p60) and
                               // the encoder crops 544 -> 540 - the
                               // height-alignment discriminator (540 is
                               // not a multiple of 8; the fpvOS gate
                               // admits it exactly, so a refusal is
                               // hardware). Takes effect at the next
                               // 540p selection (select 1080p, then
                               // 540p again). An air unit that takes it
                               // says binned544=1 in its info. 0x4e is
                               // the next free command (0x40..0x4d taken).
#define KA_CMD_DEBUG540 0x4f // TEMPORARY (run 26 bench; remove with the
                               // ground debug menu): u8 variant, u8 pokes.
                               // Variant, at the next 960x540@60
                               // selection: 0 normal (Binned 544 toggle
                               // decides, scaler default), 1 scaler 2:1
                               // forced, 2 scaler + binning_filter bit,
                               // 3 binned 960x544 forced, 4 width-lie
                               // (binned declared 1920x544), 5 ROW-BIN
                               // (sensor 0x3215=0x31 alone, 1920x540
                               // full FOV, scaler halves width). Pokes:
                               // ratio preset bits 0-1, enable preset
                               // bits 2-3, out-geom preset bits 4-5,
                               // written to ar-cvisp's scaler_* params
                               // at once, read at the next configure.
                               // An air unit that takes it says
                               // debug540=1 in its info. 0x4f is the next
                               // free command (0x40..0x4e taken).
#define KA_CMD_CODEC_CLOCK 0x52 // u16 LE MHz: the Wave521C codec clock
                               // (VIDEO > Codec Clock; 0 = bootloader
                               // rate, the default and today's
                               // behaviour, else 300/400/500/600).
                               // Vendor change_clock caps at 300
                               // ("over signoff") and never changes
                               // the mux; fpvOS wave5 codec_clock_mhz
                               // writes sel/div directly (300=
                               // adc600/2, 400=fix400, 500=fix500,
                               // 600=adc600). Live, starts at 0 every
                               // start, temperature logged while
                               // raised and reverted to 300 at
                               // 100 C. An air unit that takes it
                               // says codecclock=1 in its info.
                               // 0x52 is the next free command
                               // (0x40..0x51 are taken).
#define KA_CMD_RACE     0x4c // u8 rung 0/1/2, 0xff off: Race Mode's ladder
                               // (VIDEO > Race Mode; src/video/race.h). The
                               // ground computes a signal score and steps
                               // share/resend cap/Ring Cap/focus QP between
                               // R0 Race, R1 Cruise and R2 Weak; RACE locks
                               // R0. Fire-and-forget, refreshed at 1 Hz; on
                               // 5 s of silence the air unit falls to the
                               // R2-equivalent fail-safe, on link loss or
                               // 0xff it restores the manual Ring Cap/Link
                               // Profile/focus/share exactly. Starts off at
                               // every start. An air unit that takes it says
                               // race=1 in its info (only with an Open8030
                               // radio: the score and resend cap need it).
                               // 0x4c is the next free command (0x40..0x4b
                               // are taken).

#define KA_CMD_BITRATE_SHARE 0x53 // u32 LE permille: VIDEO > Bitrate
                               // Share, the A/B test setting (run 44).
                               // 0 = CURRENT (the default: today's
                               // strategy share x82 and fps
                               // coefficient exactly); else a flat
                               // share of throughput (menu 500/420/
                               // 360, the Race rung shares) bypassing
                               // strategy/x82/fps_coef, capped at
                               // today's share at the current MCS so
                               // it never raises the target. Race
                               // rungs win while active; Max Bitrate
                               // and 40 Mbps still bind. Starts at 0
                               // every start. An air unit that takes
                               // it says bitrateshare=1 in its info.
                               // 0x53 is the next free command
                               // (0x40..0x52 are taken; 0x50/0x51 are
                               // KA_MSG_INFO/FRAME).

// ---- the video packet ----------------------------------------------------------
// 00 00 00 01 | header (42) | extras (12) | slice | ee 29 55 9f
#define KA_PKT_START    4
#define KA_HDR_LEN      42
#define KA_EXT_LEN      12
#define KA_TRAILER_LEN  4
#define KA_PKT_OVERHEAD (KA_PKT_START + KA_HDR_LEN + KA_EXT_LEN + KA_TRAILER_LEN)

// Header byte offsets (from the header's first byte, after the start code).
#define KA_H_MAGIC    0    // 0x80
#define KA_H_SUM      1    // sum of bytes 2..41
#define KA_H_APFRAC   2    // ours: the radio clock's sub-ms part, 1/256 ms (KA_FEAT_APCLOCK)
#define KA_H_TYPE     3    // picture type (keyframe)
#define KA_H_LEN      4    // u32 LE: the slice's length (with any SEI after it)
#define KA_H_STRIP_OV 8    // ours, a strip's (KA_SLICE_STRIP): the rows it codes past each of
                           // its joins - its first ones (but the top strip's) and its last
                           // ones (but the bottom strip's) are the next strip's, not shown
#define KA_H_FPS      9    // encoded frame rate
#define KA_H_PROTO    10   // ours: KA_PROTOCOL
#define KA_H_FEAT     11   // ours: KA_FEAT_* bits
#define KA_H_PIC      12   // u16 LE: picture number
#define KA_H_WIDTH    14   // u16 LE
#define KA_H_HEIGHT   16   // u16 LE
#define KA_H_PTS      18   // u64 LE: capture time, us (MPP clock, CLOCK_MONOTONIC)
#define KA_H_RADIO_MS 26   // u32 LE: the radio clock, ms (with KA_FEAT_APCLOCK: at encoder out)
#define KA_H_CAP_MS   30   // ms from capture to the packet being built
#define KA_H_EXT_LEN  31   // KA_EXT_LEN
#define KA_H_SLICE    32   // slice index | KA_SLICE_MORE | KA_SLICE_LAST | KA_SLICE_STRIP
#define KA_H_TAG      33   // ours: KA_TAG
#define KA_H_SET_FPS  34   // the configured frame rate
// Ours (KA_FEAT_LATINFO), each a u16 LE in 10 us units, clipped to 65535:
#define KA_H_T_ENC    35   // capture -> out of the encoder
#define KA_H_T_QUEUE  37   // waiting in the air's packet ring
#define KA_H_T_WRITE  39   // the previous slice's write to the radio
#define KA_H_DEPTH    41   // u8: slices in the ring behind this one (clipped to 255)

#define KA_SLICE_INDEX 0x1f
#define KA_SLICE_MORE  0x20
#define KA_SLICE_LAST  0x40
// Ours: the slice is a strip of the picture, its index the strip's - each
// strip its own stream (its own parameter sets, a picture of the strip's
// rows), strips top to bottom, the picture's number shared. Only to a ground
// that asked for strips (KA_CMD_STRIPS).
#define KA_SLICE_STRIP 0x80

// The extras: 06 02 <XOR32 of the slice>, 06 01 <bytes sent since link-up>.
#define KA_EXT_XOR   0x02
#define KA_EXT_TOTAL 0x01

// The extras' checksum of the slice: XOR of its little-endian u32 words, then
// of the bytes left over.
static inline uint32_t ka_xor32(const uint8_t *b, uint32_t n) {
    uint32_t x = 0;
    for (uint32_t i = 0; i + 4 <= n; i += 4)
        x ^= (uint32_t)b[i] | (uint32_t)b[i + 1] << 8 | (uint32_t)b[i + 2] << 16 | (uint32_t)b[i + 3] << 24;
    for (uint32_t i = n & ~3u; i < n; i++) x ^= b[i];
    return x;
}

// The header's checksum byte: the sum of bytes 2..41.
static inline uint8_t ka_hdr_sum(const uint8_t *h) {
    uint8_t s = 0;
    for (int i = KA_H_APFRAC; i < KA_HDR_LEN; i++) s += h[i];
    return s;
}

// A time in 10 us units into a LE u16, clipped.
static inline void ka_put_t10(uint8_t *p, uint64_t t10) {
    uint64_t v = t10 > 65535 ? 65535 : t10;
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

#endif
