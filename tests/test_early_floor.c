#include "check.h"
#include "video/early_floor.h"

// Early Strip's mode-dependent floor (video/early_floor.h, run 38):
// 1080p/720p unguarded (today exactly), SCALER/BIN GATE 540 guarded
// at 90%, binned/width-lie/ROW-BIN at 80%, OFF never clamped up.
void test_early_floor(void) {
    // The asked fraction's clamp: OFF, 400..950.
    CHECK(early_frac_clamp(0) == 0);
    CHECK(early_frac_clamp(-5) == 0);
    CHECK(early_frac_clamp(1) == 400);
    CHECK(early_frac_clamp(650) == 650);
    CHECK(early_frac_clamp(900) == 900);
    CHECK(early_frac_clamp(950) == 950);
    CHECK(early_frac_clamp(1000) == 950);

    // No guard outside 540p.
    CHECK(early_floor_permille(1080, 1920, 1080, 1080) == 0);
    CHECK(early_floor_permille(720, 1920, 720, 720) == 0);

    // SCALER / BIN GATE: 960x540 capture off a 1080-row readout.
    CHECK(early_floor_permille(540, 960, 540, 1080) == 900);
    // ROW-BIN: same capture, 540 sensor rows declared.
    CHECK(early_floor_permille(540, 960, 540, 540) == 800);
    // Unreadable sensor timing: the safer floor.
    CHECK(early_floor_permille(540, 960, 540, 0) == 900);
    // BINNED 544 and WIDTH-LIE capture 544 rows.
    CHECK(early_floor_permille(540, 960, 544, 544) == 800);
    CHECK(early_floor_permille(540, 1920, 544, 544) == 800);
    // An unknown 540 capture shape guards as the slowest variant.
    CHECK(early_floor_permille(540, 1920, 540, 540) == 900);

    // Effective: OFF stays OFF at any floor; under-floor raises;
    // at/over floor and unguarded pass through.
    CHECK(early_frac_effective(0, 900) == 0);
    CHECK(early_frac_effective(0, 0) == 0);
    CHECK(early_frac_effective(500, 900) == 900);
    CHECK(early_frac_effective(650, 800) == 800);
    CHECK(early_frac_effective(850, 800) == 850);
    CHECK(early_frac_effective(900, 900) == 900);
    CHECK(early_frac_effective(400, 0) == 400);
    CHECK(early_frac_effective(550, 0) == 550);

    // Whole-picture mark guard (run 41): default row 384/540 (~71%)
    // raises to the floor row; unguarded/off/past-floor unchanged.
    CHECK(early_whole_row(540, 384, 900) == 486);
    CHECK(early_whole_row(540, 384, 800) == 432);
    CHECK(early_whole_row(1080, 768, 0) == 768);
    CHECK(early_whole_row(720, 512, 0) == 512);
    CHECK(early_whole_row(540, 0, 900) == 0);
    CHECK(early_whole_row(540, 500, 900) == 500);
    CHECK(early_whole_row(540, 486, 900) == 486);
    CHECK(early_whole_row(540, 384, 1000) == 539);
}
