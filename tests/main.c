// Host-side tests of the parts that need no SDK and no radio: make test.
#include "check.h"

int checks, failures;

int main(void) {
    test_protocol();
    test_reserved();
    test_crc();
    test_frame();
    test_json();
    test_ring();
    test_settings();
    test_model();
    test_slices();
    test_fcpoll();
    test_frame_edge();
    test_aptrack();
    test_power();
    test_standby();
    test_ringcap();
    test_link_fallback();
    test_early_frac();
    test_hts_poke();
    test_qreorder();
    test_bytecap();
    test_tdd_phase();
    test_queue_pct();
    test_led();
    test_imu();
    test_bus_watch();
    test_config();
    test_dbg();
    test_logstream();
    test_echo();
    test_lanes();
    test_chipsample();
    test_replyprio();
    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
