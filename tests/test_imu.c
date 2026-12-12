#include "imu/imu_policy.h"
#include "check.h"

void test_imu(void) {
    // FIFO flush: strictly past the watermark, not at it.
    CHECK(!imu_fifo_flush(0));
    CHECK(!imu_fifo_flush(1900));
    CHECK(imu_fifo_flush(1901));
    // Packet header: accel+gyro+timestamp packets only.
    CHECK(imu_pkt_header_ok(0x60));
    CHECK(imu_pkt_header_ok(0x7f));
    CHECK(!imu_pkt_header_ok(0x40));
    CHECK(!imu_pkt_header_ok(0x80));
    CHECK(!imu_pkt_header_ok(0x00));
    // SEI backlog drop: strictly past the cap.
    CHECK(!imu_sei_backlog_drop(400));
    CHECK(imu_sei_backlog_drop(401));
}
