// Per-stage timing of the video path, printed every 5 s (always on: a few
// lines per 5 s, cheap - it is what the ground's TDD-phase decision and the
// latency work read). capture (MPP PTS, CLOCK_MONOTONIC) -> out of the
// encoder -> the sender picks it up -> the radio has taken it (write
// acknowledged). Per-event radio/encoder chatter stays behind --bb-verbose
// (video_verbose in encoder.c and video.c).
#include "video/stats.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "camera/image.h"
#include "imu/imu.h"
#include "radio/radio.h"
#include "video/video.h"

// --bb-verbose: where each slice spends its time on the air, every 5 s.
// capture (MPP PTS, CLOCK_MONOTONIC) -> out of the encoder -> the sender
// picks it up -> the radio has taken it (write acknowledged).
#define TSTAT 4096
static struct { int first[TSTAT], last[TSTAT], queue[TSTAT], write[TSTAT], nf, nl, nq; uint64_t t0;
                int phase[TSTAT]; int nph; double phase_period_us;
                int strip_out[4][TSTAT]; int ns[4];
                int strip_queue[4][TSTAT], strip_write[4][TSTAT]; int nsq[4];
                int head_age[TSTAT], chip[TSTAT], depth[TSTAT]; int nha, nchip, ndepth;
                unsigned depth_hist[7]; } ts;   // 0, 1, 2, 3, 4-7, 8-15, 16+

static int cmp_int(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

static void tstat_line(const char *name, int *v, int n) {
    if (!n) return;
    qsort(v, n, sizeof(int), cmp_int);
    printf("  %-26s n=%4d p10 %6.2f  med %6.2f  p90 %6.2f  p99 %6.2f ms\n", name, n, v[n / 10] / 1000.0,
           v[n / 2] / 1000.0, v[n * 9 / 10] / 1000.0, v[n * 99 / 100] / 1000.0);
}

void tstat_phase(uint64_t ap_us, double frame_period_us) {
    if (frame_period_us <= 0) return;
    // Phase is only comparable within one frame period; a period change
    // (link re-formed) restarts the series rather than mixing phases.
    if (ts.phase_period_us && ts.phase_period_us != frame_period_us) ts.nph = 0;
    ts.phase_period_us = frame_period_us;
    if (ts.nph < TSTAT)
        ts.phase[ts.nph++] = (int)fmod((double)ap_us, frame_period_us);
}

void tstat_ring_sample(int depth, uint64_t head_age_us, int chip_bytes) {
    static const int bucket[] = {0, 1, 2, 3, 4, 4, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5};
    ts.depth_hist[depth < 16 ? bucket[depth < 0 ? 0 : depth] : 6]++;
    if (ts.ndepth < TSTAT) ts.depth[ts.ndepth++] = depth < 0 ? 0 : depth;
    if (ts.nha < TSTAT) ts.head_age[ts.nha++] = (int)head_age_us;
    if (chip_bytes >= 0 && ts.nchip < TSTAT) ts.chip[ts.nchip++] = chip_bytes;
}

void tstat_add(uint64_t pts, uint64_t got, uint64_t start, uint64_t end, int last_slice, int strip) {
    int a = (int)(got - pts);
    if (last_slice) { if (ts.nl < TSTAT) ts.last[ts.nl++] = a; }
    else if (ts.nf < TSTAT) ts.first[ts.nf++] = a;
    if (strip >= 0 && strip <= 3 && ts.ns[strip] < TSTAT)
        ts.strip_out[strip][ts.ns[strip]++] = a;
    if (strip >= 0 && strip <= 3 && ts.nsq[strip] < TSTAT) {
        ts.strip_queue[strip][ts.nsq[strip]] = (int)(start - got);
        ts.strip_write[strip][ts.nsq[strip]++] = (int)(end - start);
    }
    if (ts.nq < TSTAT) { ts.queue[ts.nq] = (int)(start - got); ts.write[ts.nq++] = (int)(end - start); }
    if (!ts.t0) ts.t0 = end;
    if (end - ts.t0 >= 5000000) {
        image_isp_info isp;
        image_get_info(&isp);
        printf("video: timing (5 s): exposure %u us, iso %.0f\n", isp.exp_time_us, isp.iso * 100);
        tstat_line("capture -> first slice out", ts.first, ts.nf);
        tstat_line("capture -> last slice out", ts.last, ts.nl);
        if (ts.ns[0] || ts.ns[1]) {
            char name[40];
            for (int k = 0; k < 4; k++) {
                if (!ts.ns[k]) continue;
                snprintf(name, sizeof(name), "capture -> strip %d out", k);
                tstat_line(name, ts.strip_out[k], ts.ns[k]);
            }
        }
        tstat_line("slice out -> send start", ts.queue, ts.nq);
        tstat_line(video_send_window() > 1 ? "send call (window wait)" : "send start -> radio ack", ts.write, ts.nq);
        // Per strip, the queue/write split (strip 0 gates the beam race;
        // the aggregate lines above mix the strips together).
        if (ts.nsq[0] || ts.nsq[1]) {
            char name[40];
            for (int k = 0; k < 4; k++) {
                if (!ts.nsq[k]) continue;
                snprintf(name, sizeof(name), "strip %d queue", k);
                tstat_line(name, ts.strip_queue[k], ts.nsq[k]);
                snprintf(name, sizeof(name), "strip %d write", k);
                tstat_line(name, ts.strip_write[k], ts.nsq[k]);
            }
        }
        // The ring as the sender found it, and Ring Cap's counters. Always
        // printed: with the cap off this is the measurement that sizes it.
        {
            unsigned pauses = __atomic_exchange_n(&ringcap_pauses, 0, __ATOMIC_RELAXED);
            unsigned pause_ms = __atomic_exchange_n(&ringcap_pause_ms, 0, __ATOMIC_RELAXED);
            unsigned dropped = __atomic_exchange_n(&ringcap_dropped_capture, 0, __ATOMIC_RELAXED);
            unsigned stale_p = __atomic_exchange_n(&ringcap_stale_pics, 0, __ATOMIC_RELAXED);
            unsigned stale_s = __atomic_exchange_n(&ringcap_stale_slices, 0, __ATOMIC_RELAXED);
            int cap = video_ring_cap_ms();
            printf("  ring depth hist 0:%u 1:%u 2:%u 3:%u 4-7:%u 8-15:%u 16+:%u\n",
                   ts.depth_hist[0], ts.depth_hist[1], ts.depth_hist[2], ts.depth_hist[3],
                   ts.depth_hist[4], ts.depth_hist[5], ts.depth_hist[6]);
            tstat_line("ring head age", ts.head_age, ts.nha);
            // Depth and chip percentiles (run 41): the histogram
            // buckets hide the tail the Ring Cap allowance is sized
            // from; p50/p95/p99/max name it. Log-only.
            if (ts.ndepth) {
                qsort(ts.depth, ts.ndepth, sizeof(int), cmp_int);
                printf("  %-26s n=%4d p50 %6d  p95 %6d  p99 %6d  max %6d slices\n",
                       "ring depth", ts.ndepth,
                       tstat_pct_sorted(ts.depth, ts.ndepth, 500),
                       tstat_pct_sorted(ts.depth, ts.ndepth, 950),
                       tstat_pct_sorted(ts.depth, ts.ndepth, 990),
                       ts.depth[ts.ndepth - 1]);
            }
            if (ts.nchip) {
                qsort(ts.chip, ts.nchip, sizeof(int), cmp_int);
                printf("  %-26s n=%4d p50 %6d  p90 %6d  p95 %6d  p99 %6d  max %6d bytes\n",
                       "chip TX queue", ts.nchip,
                       tstat_pct_sorted(ts.chip, ts.nchip, 500),
                       tstat_pct_sorted(ts.chip, ts.nchip, 900),
                       tstat_pct_sorted(ts.chip, ts.nchip, 950),
                       tstat_pct_sorted(ts.chip, ts.nchip, 990),
                       ts.chip[ts.nchip - 1]);
            }
            if (cap > 0)
                printf("  ring cap %d ms: %u pauses (%u ms), %u dropped at capture, "
                       "%u stale pictures (%u slices) dropped\n",
                       cap, pauses, pause_ms, dropped, stale_p, stale_s);
            else
                printf("  ring cap off\n");
            if (video_race_rung() >= 0)
                printf("  race R%d trim %d permille\n",
                       video_race_rung(), video_race_trim());
            ts.nha = ts.nchip = ts.ndepth = 0;
            memset(ts.depth_hist, 0, sizeof(ts.depth_hist));
            ts.nsq[0] = ts.nsq[1] = ts.nsq[2] = ts.nsq[3] = 0;
        }
        if (ts.nph) {
            char name[64];
            snprintf(name, sizeof(name), "last strip out, phase in TDD frame (period %.2f ms)",
                     ts.phase_period_us / 1000.0);
            tstat_line(name, ts.phase, ts.nph);
            ts.nph = 0;
        }
        if (video_send_window() > 1) {
            static int lat[1024];
            uint32_t partial = 0, lost = 0;
            int n = bbc_take_latencies(&radio_video, lat, 1024, &partial, &lost);
            tstat_line("write -> radio ack", lat, n);
            if (partial || lost) printf("  %u partial acknowledgements, %u writes never acknowledged\n", partial, lost);
        }
        if (imu_dev) {
            static uint64_t last_samples, last_sei_bytes;
            uint64_t n, sn, sb;
            uint32_t ov, lost;
            double per;
            imu_stats(&n, &ov, &lost, &per, &sn, &sb);
            printf("  imu: %llu samples in 5 s, period %.1f us, %u FIFO overflows, %u packets lost, SEI %llu B/s\n",
                   (unsigned long long)(n - last_samples), per, ov, lost, (unsigned long long)(sb - last_sei_bytes) / 5);
            last_samples = n;
            last_sei_bytes = sb;
        }
        ts.nf = ts.nl = ts.nq = 0; ts.ns[0] = ts.ns[1] = ts.ns[2] = ts.ns[3] = 0;
        ts.t0 = end;
    }
}
