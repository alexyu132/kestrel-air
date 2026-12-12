// Early Strip's mode-dependent floor (run 38): pure logic the host
// tests can drive. encoder.c owns the marks; this decides how early a
// strip may start in each picture mode.
//
// The race (encoder.c, round9 540-arscaler-earlystrip.md section 4):
// a strip of H coded rows may start at fraction f only if the encoder
// cannot reach the strip's last row before it lands,
// f >= 1 - Le/Lc_dst, with Lc_dst the us per *coded* row landing and
// Le the encoder's us/row. At 1080p Lc_dst is the sensor line
// (~14.8 us) and 50% is bench-clean / 55% the flight value. The 540p
// variants change Lc_dst, so the same fraction tears there for
// reasons unrelated to the variant under test:
//
// - SCALER / BIN GATE (CVISP 2:1 from a 1920x1080 readout): a coded
//   row lands every two sensor rows, Lc_dst ~29.6 us, Le960 ~3.9
//   modelled, floor ~0.87. Guard at 900 per mille.
// - BINNED 544 / WIDTH-LIE (sensor binned, 544 rows in ~8 ms) and
//   ROW-BIN (1920x540, scaler halves width only): Lc_dst ~14.8 us,
//   floor ~0.74. Guard at 800 per mille.
//
// Le960 is a model until the strip timing log's min/mean measures it;
// these floors are bench guards with margin, not defaults, and move
// with the measured value. 0 (OFF, marks at each strip's last row)
// is always safe and never clamped up. The guard clamps the
// effective fraction only; the requested value is kept and logged,
// so a bench log names both.
#pragma once

// The fraction as asked, clamped to what the menu can offer:
// 0 off, else 400..950 per mille (950 exists so the SCALER floor
// can be set by hand, not only reached by the guard).
static inline int early_frac_clamp(int f) {
    if (f <= 0) return 0;
    if (f < 400) return 400;
    if (f > 950) return 950;
    return f;
}

// The floor for this channel, per mille; 0 where no guard applies
// (every non-540 picture: 1080p/720p keep today's behaviour exactly).
// pic_h is the coded picture height, cap_w/cap_h the capture format,
// sensor_rows the sensor mode's active rows (0: unreadable).
static inline int early_floor_permille(int pic_h, int cap_w, int cap_h,
                                       unsigned sensor_rows) {
    if (pic_h != 540) return 0;
    // Binned 544 and width-lie both capture 544 rows.
    if (cap_h == 544) return 800;
    if (cap_w == 960 && cap_h == 540) {
        // ROW-BIN declares 540 sensor rows; SCALER/BIN GATE read the
        // full 1080. Unreadable timing takes the safer floor (the
        // marks are off then anyway: early_row needs the timing).
        return sensor_rows == 540 ? 800 : 900;
    }
    // A 540 picture in any other capture shape is not a known
    // variant; guard it as the slowest-landing one.
    return 900;
}

// The whole-picture mark row (run 41): a whole picture goes at
// KA_EARLY_ROW (default 64/90 of the height, ~71%), which the strip
// floor never guarded - at 540p that is under both floors (80/90%),
// so a whole-picture 540 bench (strips lapsed or off) could tear by
// design exactly as an unguarded strip would. Raise the mark to the
// floor's row; 0 (no early mark, depth 2+) and unguarded modes pass
// through unchanged, and a mark already past the floor stays.
static inline int early_whole_row(int pic_h, int requested_row, int floor) {
    if (requested_row <= 0 || floor <= 0 || pic_h <= 0) return requested_row;
    int floor_row = pic_h * floor / 1000;
    if (floor_row > pic_h - 1) floor_row = pic_h - 1;
    return requested_row < floor_row ? floor_row : requested_row;
}

// What the marks actually run: OFF stays OFF, anything under the
// floor is raised to it.
static inline int early_frac_effective(int requested, int floor) {
    if (requested <= 0) return 0;
    return requested < floor ? floor : requested;
}
