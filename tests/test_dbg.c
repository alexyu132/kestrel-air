#include "unit/dbg_cmd.h"
#include "check.h"

void test_dbg(void) {
    // The stock subset board.c handles; everything else is unknown.
    CHECK(dbg_cmd_classify(0x82) == DBG_CMD_STATUS);
    CHECK(dbg_cmd_classify(0x85) == DBG_CMD_BITRATE);
    CHECK(dbg_cmd_classify(0x86) == DBG_CMD_PAIR);
    CHECK(dbg_cmd_classify(0x00) == DBG_CMD_UNKNOWN);
    CHECK(dbg_cmd_classify(0x83) == DBG_CMD_UNKNOWN);
    CHECK(dbg_cmd_classify(0xff) == DBG_CMD_UNKNOWN);
    // Unknown flood: first and every hundredth logged, the rest counted.
    CHECK(dbg_unknown_should_log(1));
    CHECK(!dbg_unknown_should_log(2));
    CHECK(!dbg_unknown_should_log(99));
    CHECK(dbg_unknown_should_log(100));
    CHECK(!dbg_unknown_should_log(101));
    CHECK(dbg_unknown_should_log(200));
}
