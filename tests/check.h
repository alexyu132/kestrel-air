// A minimal test harness: CHECK counts failures and says where.
#pragma once
#include <stdio.h>

extern int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

void test_protocol(void);
void test_crc(void);
void test_frame(void);
void test_json(void);
void test_ring(void);
void test_settings(void);
void test_model(void);
void test_slices(void);
void test_fcpoll(void);
void test_frame_edge(void);
void test_aptrack(void);
void test_power(void);
void test_standby(void);
void test_n3(void);
void test_genlock(void);
void test_ringcap(void);
void test_camlock(void);
void test_race(void);
void test_early_floor(void);
void test_queue_pct(void);
void test_led(void);
void test_imu(void);
void test_bus_watch(void);
void test_config(void);
void test_dbg(void);
