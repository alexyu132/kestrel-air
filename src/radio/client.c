// The bbclient interface on ar_libre's client library
// (https://github.com/gehee/ar_libre): the radio straight through arlink.ko's
// /dev/arlink0 or the stock /dev/artosyn_sdio, with no radio daemon.
//
// The library connects once for the whole process and subscribes to every
// event itself; the calls here map onto it one for one. Pipelined writes
// (bbc_write_async, --bb-window above 1) are written synchronously for now.
#include "radio/client.h"
#include "radio/replyprio.h"
#include "app/settings.h"

void bbc_bus_watchdog_start(void);   // below
#include <arlink.h>
#include <dirent.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "common/clock.h"
#include "radio/bus_watch.h"

static pthread_mutex_t conn_mtx = PTHREAD_MUTEX_INITIALIZER;
static bb_host_t *bb_host;
static bb_dev_handle_t *bb_dev;

// The library's reader thread carries every reply from the radio. A video
// write is not over until its reply has come through that thread, and the send
// thread (FIFO 30, video/video.c) starts no other slice before then - nor does
// any request to the radio come back sooner. The thread inherits the scheduling
// of whoever connects, which is main's SCHED_OTHER: with everything either side
// of it real-time (the kernel's SDIO threads at 50, read 40, send 30), each
// slice still waited its turn behind the image, telemetry and log threads.
// So the connect is made at the priority the reader is to have: above the two
// video threads that wait on it, below the kernel's interrupt threads. Its work
// is a frame split and a wake-up; events are only queued there (radio.c).
// The library's heartbeat inherits it too: one empty frame every 120 ms.
// Which of this process's threads run at FIFO prio: what the scheduler says, not
// what was asked of it.
static int threads_at(int prio) {
    DIR *d = opendir("/proc/self/task");
    int n = 0;
    for (struct dirent *e; d && (e = readdir(d));) {
        const int tid = atoi(e->d_name);
        struct sched_param sp;
        if (tid > 0 && sched_getscheduler(tid) == SCHED_FIFO && !sched_getparam(tid, &sp) && sp.sched_priority == prio) n++;
    }
    if (d) closedir(d);
    return n;
}

static int connect_host(void) {
    const int asked = env_int("KA_REPLY_PRIO", REPLY_PRIO), prio = reply_prio(asked);
    int policy = SCHED_OTHER, before = 0, e = 0;
    struct sched_param was = { 0 }, sp = { .sched_priority = prio };
    if (prio != asked)
        printf("sched: radio replies: KA_REPLY_PRIO %d IS NEITHER 0 NOR %d-%d, TAKEN AS %d\n",
               asked, REPLY_PRIO_MIN, REPLY_PRIO_MAX, prio);
    if (prio) {
        before = threads_at(prio);
        e = pthread_getschedparam(pthread_self(), &policy, &was);
        if (!e) e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    }
    const int r = bb_host_connect(&bb_host, NULL, 0);
    if (prio && !e) {
        const int back = pthread_setschedparam(pthread_self(), policy, &was);
        if (back) printf("sched: radio replies: THE CONNECTING THREAD STAYS AT FIFO %d (%s)\n", prio, strerror(back));
        // This thread is counted out where it could not be put back.
        const int on = threads_at(prio) - before - (back != 0);
        if (r == 0 && on > 0)
            printf("sched: radio replies: SCHED_FIFO %d, %d threads of the library's running at it\n", prio, on);
        else if (r == 0)
            printf("sched: radio replies: SCHED_FIFO %d ASKED, NO THREAD OF THE LIBRARY'S RUNS AT IT\n", prio);
    } else if (r == 0) {
        printf("sched: radio replies: SCHED_OTHER (%s)\n",
               e ? strerror(e) : "KA_REPLY_PRIO=0");
    }
    return r;
}

// Connect on first use; 0 once connected.
static int ensure_connected(void) {
    pthread_mutex_lock(&conn_mtx);
    if (!bb_dev) {
        bb_dev_list_t *list = NULL;
        if (!bb_host && connect_host() != 0) {
            bb_host = NULL;
        } else if (bb_dev_getlist(bb_host, &list) > 0) {
            bb_dev = bb_dev_open(list[0]);
            bb_dev_freelist(list);
            if (bb_dev) printf("radio: radio through %s\n", arlink_version());
        }
    }
    int r = bb_dev ? 0 : -1;
    pthread_mutex_unlock(&conn_mtx);
    return r;
}

int bbc_hello(void) {
    static int watchdog_started;
    if (!watchdog_started++) bbc_bus_watchdog_start();
    return ensure_connected() ? -1 : 1;           // one baseband
}

// Incoming data, handed to the socket's callback as it comes.
static void *reader(void *arg) {
    bbc_sock *s = arg;
    static __thread uint8_t buf[16384];
    while (s->alive) {
        const uint64_t t0 = mono_us();
        int n = bb_socket_read(s->fd, buf, sizeof(buf), 100);
        if (n <= 0) {
            // Nothing at once rather than after the wait: the radio has gone
            // (the bus watchdog below restarts the unit). No spinning meanwhile.
            if (mono_us() - t0 < 20000) usleep(100000);
            continue;
        }
        pthread_mutex_lock(&s->mtx);
        bbc_rx_cb rx = s->rx;
        void *rx_arg = s->rx_arg;
        pthread_mutex_unlock(&s->mtx);
        if (rx) rx(buf, (uint32_t)n, rx_arg);
    }
    return NULL;
}

// Each piece's answer, from the library on the writing thread. A call that comes
// back short is one count however many pieces of it the radio refused: up to
// seven behind the first, on a radio that queues one.
static void on_piece(int fd, uint32_t len, int32_t taken, uint64_t ns, void *arg) {
    (void)fd; (void)ns;
    bbc_sock *s = arg;
    pthread_mutex_lock(&s->mtx);
    s->pieces++;
    if (taken > 0) s->cut += (uint32_t)taken < len;
    else if (taken <= -256) s->refused++;      // the radio's own codes: -263, -264
    else s->unanswered++;                      // -ETIMEDOUT and the like
    pthread_mutex_unlock(&s->mtx);
}

int bbc_open(bbc_sock *s, int slot, int bb_port,
             uint32_t tx_buf, uint32_t rx_buf, bbc_rx_cb rx, void *rx_arg) {
    memset(s, 0, sizeof(*s));
    s->fd = -1;
    s->slot = slot;
    s->port = bb_port;
    s->rx = rx;
    s->rx_arg = rx_arg;
    if (ensure_connected()) return -1;
    bb_sock_opt_t opt = { tx_buf, rx_buf };
    int fd = bb_socket_open(bb_dev, slot, (uint32_t)bb_port, 0x23, &opt);   // stock's flags
    if (fd < 0) {
        fprintf(stderr, "radio: socket %d/%d refused (%d)\n", slot, bb_port, fd);
        return -1;
    }
    s->fd = fd;
    pthread_mutex_init(&s->mtx, NULL);
    pthread_cond_init(&s->cv, NULL);
    arlink_socket_on_write(fd, on_piece, s);
    s->alive = 1;
    if (pthread_create(&s->reader, NULL, reader, s)) {
        s->alive = 0;
        bb_socket_close(fd);
        s->fd = -1;
        return -1;
    }
    return 0;
}

void bbc_set_rx(bbc_sock *s, bbc_rx_cb rx, void *rx_arg) {
    pthread_mutex_lock(&s->mtx);
    s->rx_arg = rx_arg;
    s->rx = rx;
    pthread_mutex_unlock(&s->mtx);
}

static int write_one(bbc_sock *s, const void *data, uint32_t len, int timeout_ms, int batch) {
    if (!s->alive) return -1;
    uint64_t t0 = mono_us();
    int w = batch ? arlink_socket_write_all(s->fd, data, len, timeout_ms)
                  : bb_socket_write(s->fd, data, len, timeout_ms);
    pthread_mutex_lock(&s->mtx);
    if (w > 0) {
        if (s->nlat < 1024) s->lat_us[s->nlat++] = (int)(mono_us() - t0);
        if ((uint32_t)w < len) s->partial++;
    } else {
        s->lost++;
    }
    pthread_mutex_unlock(&s->mtx);
    return w > 0 ? w : -1;
}

int bbc_write(bbc_sock *s, const void *data, uint32_t len, int timeout_ms) {
    return write_one(s, data, len, timeout_ms, 0);
}

// ar_libre measured the wait it saves on an air unit's SDIO: the next piece of
// a slice went ~1.1 ms after the last one (p90 1.8), back to back 0.7 (p90
// 1.0). Open8030 as an air unit queues five writes on the video port. A radio
// that queues one (stock) refuses a write that comes too soon, and one that
// queues five the sixth: nothing is lost - the library then goes by the radio's
// own count, and the caller sends the rest again - but the refused write's time
// on the bus is. How often is on the 5 s "pkt size" line (stats.c).
int bbc_write_slice(bbc_sock *s, const void *data, uint32_t len, int timeout_ms) {
    static int said;
    const int batch = bbc_write_batch();
    if (!said) {
        said = 1;
        printf("radio: a slice's writes go %s\n", batch ? "back to back" : "one at a time (KA_WRITE_BATCH=0)");
    }
    return write_one(s, data, len, timeout_ms, batch);
}

int bbc_write_batch(void) {
    static int batch = -1;
    if (batch < 0) batch = env_int("KA_WRITE_BATCH", 1) != 0;
    return batch;
}

int bbc_ioctl_connect(bbc_ioctl_conn *c) {
    memset(c, 0, sizeof(*c));
    c->fd = -1;
    pthread_mutex_init(&c->mtx, NULL);
    return ensure_connected();
}

int bbc_ioctl(bbc_ioctl_conn *c, uint32_t req, const void *in, uint32_t inlen,
              void *out, uint32_t outlen, uint32_t *got, int timeout_ms) {
    (void)c;
    int r = arlink_request(req, in, inlen, out, outlen, got, timeout_ms);
    return r < 0 ? -1 : r;
}

// Synchronous for now: the whole buffer written before returning.
int bbc_write_async(bbc_sock *s, const void *data, uint32_t len, int window, int timeout_ms) {
    (void)window;
    const uint8_t *p = data;
    uint32_t off = 0;
    while (off < len) {
        int w = bbc_write_slice(s, p + off, len - off, timeout_ms);
        if (w <= 0) break;
        off += (uint32_t)w;
    }
    return off ? (int)off : -1;
}

int bbc_take_latencies(bbc_sock *s, int *out, int max, bbc_write_counts *counts) {
    pthread_mutex_lock(&s->mtx);
    int n = s->nlat < max ? s->nlat : max;
    memcpy(out, s->lat_us, n * sizeof(int));
    s->nlat = 0;
    *counts = (bbc_write_counts){ s->partial, s->lost, s->pieces, s->refused, s->cut, s->unanswered };
    s->partial = s->lost = s->pieces = s->refused = s->cut = s->unanswered = 0;
    pthread_mutex_unlock(&s->mtx);
    return n;
}

// The library already has every event subscribed; this only registers the
// callback, which has the same signature. e->fd keeps the event number.
int bbc_subscribe(bbc_event *e, int event, bbc_event_cb cb, void *arg) {
    memset(e, 0, sizeof(*e));
    e->fd = -1;
    e->cb = cb;
    e->arg = arg;
    if (ensure_connected() || arlink_subscribe(event, cb, arg)) return -1;
    e->fd = event;
    return 0;
}

void bbc_unsubscribe(bbc_event *e) {
    if (e->fd < 0) return;
    arlink_subscribe(e->fd, NULL, NULL);
    e->fd = -1;
}

void bbc_close(bbc_sock *s) {
    if (s->alive) {
        s->alive = 0;
        pthread_join(s->reader, NULL);
    }
    if (s->fd >= 0) bb_socket_close(s->fd);
    s->fd = -1;
}

// ---- the radio bus watchdog ------------------------------------------------
// If transfers on the radio's bus keep failing (bus_errors in arlink.ko's
// stats; a plain loss of the RF link does not count), the chip is wedged:
// every later write fails until the unit is rebooted (seen 2026-10-04 under a
// steady stream, as a CMD53 timeout). One failed transfer is not that: a
// transfer that fails and the next ones go through is a bus that recovered
// (a CRC error, say), and rebooting for it cost half a minute of video. So:
// wedged is bus errors still coming with nothing written, WEDGED_SECS seconds
// running, or FLAKY_ERRORS of them within FLAKY_SECS. Nor does the radio come
// back to this process if the chip resets (a brown-out): it drops to its boot
// ROM, arlink.ko uploads the firmware again and a new device appears, while
// the library's connection stays on the old one and every call fails. Seen
// here as the stats file going away or the upload count moving. Better a
// clean restart than a stream that never comes back: exit with status 2,
// which air/run-kestrel-air.sh answers with a reboot.

#define ARLINK_STATS "/sys/class/misc/arlink0/stats"
#define WEDGED_SECS 3
#define FLAKY_ERRORS 50
#define FLAKY_SECS 10

static void radio_lost(const char *why) {
    printf("radio: %s: exiting so the unit restarts\n", why);
    fflush(stdout);
    _exit(2);
}

static void *bus_watchdog(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "bus-watchdog");
    /* Run 53: a 1 s stats-file poll - never real-time, whatever
     * thread first called bbc_hello() and spawned it. */
    { struct sched_param sp = {0};
      pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp); }
    int seen = 0;                       // the running chip's stats were read once
    unsigned long long uploads0 = 0, errors0 = 0, frames0 = 0;
    unsigned long long run_errors = 0;  // bus errors since this run of them began
    uint64_t run_start = 0, last_error = 0;
    int bad_secs = 0;                   // seconds in a row: bus errors, nothing written
    char why[96];
    for (;;) {
        sleep(1);
        FILE *f = fopen(ARLINK_STATS, "r");
        if (!f) {
            // Never there: the stock driver, or a radio not up yet.
            if (seen) radio_lost("the radio's device went away (the chip reset?)");
            continue;
        }
        char line[96];
        unsigned long long n, errors = 0, frames = 0, uploads = 0;
        int have_uploads = 0;
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "bus_errors %llu", &n) == 1) errors = n;
            else if (sscanf(line, "tx_frames %llu", &n) == 1) frames = n;
            else if (sscanf(line, "uploads %llu", &n) == 1) { uploads = n; have_uploads = 1; }
        }
        fclose(f);
        if (!have_uploads) {
            // Run 54: blind was silent - a stats file without the
            // uploads line (a driver that does not report it) left
            // the watchdog polling forever, watching nothing, with
            // no trace. Said once; the poll itself is unchanged.
            static int blind_said;
            if (!blind_said) {
                blind_said = 1;
                printf("radio: bus watchdog blind - %s has no uploads line, "
                       "a wedged bus will not be caught\n", ARLINK_STATS);
                fflush(stdout);
            }
            continue;
        }
        if (!seen) {                    // what came before this process is not counted
            seen = 1;
            uploads0 = uploads;
            errors0 = errors;
            frames0 = frames;
            continue;
        }
        if (uploads != uploads0)
            radio_lost("the radio's firmware was uploaded again (the chip reset)");

        const uint64_t now = mono_ms();
        // Run 54: a counter going backwards is the stats re-basing
        // under us, not billions of new errors (unsigned underflow
        // used to exit for a reboot on the spot). Re-baseline and
        // say so once per run of errors.
        int rebased = 0;
        const unsigned long long new_errors = bus_counter_delta(errors, errors0, &rebased);
        const unsigned long long new_frames = bus_counter_delta(frames, frames0, NULL);
        if (rebased && !run_start)
            printf("radio: bus stats counters went backwards - re-baselined, not a wedge\n");
        errors0 = errors;
        frames0 = frames;
        if (new_errors) {
            if (!run_start) {
                run_start = now;
                run_errors = 0;
                printf("radio: the radio bus failed a transfer, watching it\n");
            }
            run_errors += new_errors;
            last_error = now;
            bad_secs = new_frames ? 0 : bad_secs + 1;
        } else {
            bad_secs = 0;
        }
        if (bad_secs >= WEDGED_SECS) {
            snprintf(why, sizeof(why), "the radio bus keeps failing and nothing gets through (%llu errors)",
                     run_errors);
            radio_lost(why);
        }
        if (run_start && run_errors >= FLAKY_ERRORS && now - run_start <= FLAKY_SECS * 1000) {
            snprintf(why, sizeof(why), "the radio bus keeps failing (%llu errors in %llu s)", run_errors,
                     (unsigned long long)((now - run_start) / 1000 + 1));
            radio_lost(why);
        }
        if (run_start && now - last_error >= FLAKY_SECS * 1000) {
            printf("radio: the radio bus recovered (%llu failed transfers)\n", run_errors);
            fflush(stdout);
            run_start = 0;
        }
    }
    return NULL;
}

void bbc_bus_watchdog_start(void) {
    pthread_t t;
    if (!pthread_create(&t, NULL, bus_watchdog, NULL)) pthread_detach(t);
    else printf("radio: bus watchdog thread failed to start - no watchdog\n");
}
