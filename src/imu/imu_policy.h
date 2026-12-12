// The IMU thread's flush/drop decisions, pure so the host tests pin them:
// when a FIFO read is treated as lost data, and when the SEI path drops a
// stale backlog instead of carrying it.
#pragma once
#include <stdint.h>

// FIFO bytes past this: about to overwrite in stream mode, flush+resync.
#define IMU_FIFO_FLUSH_BYTES 1900
// Samples queued for SEI past this: drop to the newest batch, flag it.
#define IMU_SEI_BACKLOG_MAX 400

static inline int imu_fifo_flush(unsigned bytes) { return bytes > IMU_FIFO_FLUSH_BYTES; }
static inline int imu_pkt_header_ok(uint8_t h) { return (h & 0xe0) == 0x60; }
static inline int imu_sei_backlog_drop(uint64_t queued) { return queued > IMU_SEI_BACKLOG_MAX; }
