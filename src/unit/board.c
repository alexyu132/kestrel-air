// The rest of the board, as the stock air app drives it: the pairing
// button, the two LEDs, and the debug command port.
//
// - Button: /sys/class/gpio/gpio0/value, active low. Any press shorter than
//   8 s pairs on release; holding 8 s sends "40 00 01" to the upgrade daemon
//   on 127.0.0.1:6444 (and keeps timing). MSP 190 and debug command 0x86 ask
//   for pairing too, through a flag this thread services.
// - LEDs: red gpio63, green gpio8, a 100 ms state machine: radio init failed,
//   SoC over 90 C, pairing, no camera (ours), no link, encoder stalled, all well.
// - Debug commands on UDP 4486 (the subset that does something here).
//
// The platform backend owns key/LED access. P1 uses Linux input and LED
// classes; it pairs on release and has no legacy long-hold upgrade action.
//
// Ours: app_run starts all of it before the camera, and a camera that fails
// does not end the app, so the key pairs whatever the camera does (a P1 Air
// whose sensor our driver does not know: the key did nothing at all).

#include "unit/board.h"
#include "unit/led_state.h"
#include "unit/dbg_cmd.h"
#include "platform/platform.h"
#include "video/video.h"
#include "app/state.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "radio/radio.h"
#include "app/config.h"
#include "common/clock.h"

#define LED_R 1
#define LED_G 0
#define USER_CFG cfg_peer_path()

static volatile int manu_trig;
static volatile int pairing;

// ---- LEDs -----------------------------------------------------------------

static void gpio_set(int red, int on) { platform_led_set(red, on); }

static void led(int r, int g) {
    gpio_set(LED_R, r);
    gpio_set(LED_G, g);
}

void board_leds_boot(void) { led(0, 1); }

// Timer 1, every 100 ms: the first matching state wins.
static void *led_thread(void *arg) {
    (void)arg;
    int T = 0, TG = 0, B = 0, P = 0;
    enum led_state shown = LED_OK;
    int first = 1;
    for (;;) {
        usleep(100000);
        int down = !radio_connected(), stalled = video_stream_flag == 0;
        // Run 51: LED changes were visible only on the unit - a bench
        // log could not say what it showed in a window.
        const enum led_state state = led_state_decide(
            radio_init_failed, shared.cpu_hot, pairing,
            atomic_load(&shared.camera_failed), down, stalled);
        if (first || state != shown) {
            printf("board: LED %s\n", led_state_name(state));
            shown = state; first = 0;
        }
        if (state == LED_RADIO_FAILED) {                  // 2 s red blinking, 1 s dark, 1 s green
            if (P <= 1) {
                gpio_set(LED_R, ~B & 1);
                gpio_set(LED_G, 0);
                T = 0;
                if (++B == 10) { B = 0; P++; }
            } else if (++T >= 10) {
                T = 0;
                gpio_set(LED_R, 0);
                gpio_set(LED_G, B == 0);
                B ^= 1;
                if (B == 0) P = 0;
            }
        } else if (state == LED_CPU_HOT) {              // red and green alternating, 200 ms
            if (++T >= 2) {
                T = 0;
                if (TG) led(1, 0); else led(0, 1);
                TG ^= 1;
            }
        } else if (state == LED_PAIRING) {                  // solid red
            led(1, 0);
        } else if (state == LED_CAMERA_FAILED) {   // ours: red blinking 500 ms
            if (++T >= 5) { T = 0; led(TG, 0); TG ^= 1; }
        } else if (state == LED_NO_LINK) {                     // green blinking 200 ms
            if (++T >= 2) { T = 0; led(0, TG); TG ^= 1; }
        } else if (state == LED_STALLED) {                  // green blinking 1 s
            if (++T >= 10) { T = 0; led(0, TG); TG ^= 1; }
        } else {                               // solid green
            led(0, 1);
        }
    }
    return NULL;
}

// ---- pairing --------------------------------------------------------------

int board_pairing(void) { return pairing; }

void board_trigger_pairing(void) {
    puts("board: pairing asked for by the flight controller");
    manu_trig = 1;
}

// The paired ground's address, saved only if it changed.
static void save_peer_mac(const uint8_t m[4]) {
    int old[4];
    if (cfg_json_ints(USER_CFG, "bb_mac_addr_0", old, 4) == 4 && (old[0] & 0xff) == m[0] &&
        (old[1] & 0xff) == m[1] && (old[2] & 0xff) == m[2] && (old[3] & 0xff) == m[3]) {
        puts("board: the same ground as before, not saved");
        return;
    }
    char arr[64];
    snprintf(arr, sizeof(arr), "[\"0x%02X\", \"0x%02X\", \"0x%02X\", \"0x%02X\"]", m[0], m[1], m[2], m[3]);
    // Two writes, not one transaction (run 55): name the stage that
    // failed, so a half-saved pairing reads as what it is. Position
    // first: a cut between them keeps the old ground, not a new
    // ground at a stale ring position.
    if (cfg_json_set(USER_CFG, "save_candidate_position", "0")) {
        puts("board: paired, but saving the ring position failed - ground not saved");
        return;
    }
    if (cfg_json_set(USER_CFG, "bb_mac_addr_0", arr)) {
        puts("board: paired, ring position saved but the ground itself failed to save");
        return;
    }
    printf("board: saved ground %d, mac=[%02X %02X %02X %02X]\n", 0, m[0], m[1], m[2], m[3]);
}

static void do_match(void) {
    uint8_t mac[4];
    // The board starts before the radio (app_run): a press while the radio is
    // still coming up, or after it failed, has nothing to pair with.
    if (!atomic_load(&shared.radio_up)) {
        puts(radio_init_failed ? "board: no radio, cannot pair" : "board: the radio is not up yet, press again in a moment");
        return;
    }
    pairing = 1;
    int r = radio_match(30000, mac);
    pairing = 0;
    if (r == 0) {
        printf("board: paired, mac=[%02X %02X %02X %02X]\n", mac[0], mac[1], mac[2], mac[3]);
        save_peer_mac(mac);
    } else {
        puts("board: pairing failed");
    }
}

// The stock upgrade daemon listens on 6444.
static void upgrade_key_send(void) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a;
    const uint8_t msg[3] = { 0x40, 0x00, 0x01 };
    if (s < 0) return;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(6444);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sendto(s, msg, sizeof(msg), 0, (struct sockaddr *)&a, sizeof(a));
    close(s);
}

static int key_read(int fd, char *c) { return platform_key_read(fd, c); }

static void *key_thread(void *arg) {
    (void)arg;
    char c;
    int fd = platform_key_open();
    if (fd < 0) puts("board: cannot open the key input");
    for (;;) {
        if (manu_trig) {
            puts("board: pairing asked for");
            do_match();
            usleep(10000);
            manu_trig = 0;
        }
        if (fd < 0) { usleep(20000); continue; }
        int n = key_read(fd, &c);
        if (n <= 0) { printf("board: key read failed (1, %d)\n", n); break; }
        if (c == '1') { usleep(20000); continue; }             // released
        if ((n = key_read(fd, &c)) <= 0) { puts("board: key read failed (2)"); break; }
        if (c == '1') continue;                                // a glitch
        uint32_t t0 = mono_ms32();
        printf("board: key %c\n", c);
        for (;;) {
            if (key_read(fd, &c) <= 0) { puts("board: key read failed (3)"); usleep(30000); break; }
            uint32_t dt = mono_ms32() - t0;
            if (c != '0') {                                    // released: pair
                printf("board: key %c held %u ms: pairing\n", c, dt);
                do_match();
                usleep(30000);
                break;
            }
            if (dt >= 8000 && platform_key_upgrade()) {                                  // held 8 s: upgrade
                upgrade_key_send();
                printf("board: key held %u ms: upgrade mode\n", dt);
                usleep(30000);
                break;
            }
            usleep(10000);
        }
    }
    close(fd);
    return NULL;
}

// ---- debug commands (UDP 4486) --------------------------------------------
// Unauthenticated, stock's subset, on every interface (the USB link is
// the only one with an address on a P1 Air; a Lite's may differ, so no
// bind address is assumed here). Run 56: every handled command is
// logged with its source - a pairing ask or a bitrate set from the
// network was previously indistinguishable from the button - and
// unknown commands are counted instead of one log line per packet.

static void *dbg_thread(void *arg) {
    (void)arg;
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a;
    uint8_t b[1024];
    unsigned long unknown = 0;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(4486);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (s < 0 || bind(s, (struct sockaddr *)&a, sizeof(a)) < 0) {
        perror("dbg cmd bind");
        return NULL;
    }
    printf("board: debug commands on UDP 4486 (unauthenticated: status, bitrate, pairing)\n");
    for (;;) {
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        int n = (int)recvfrom(s, b, sizeof(b), 0, (struct sockaddr *)&from, &flen);
        if (n <= 0) continue;
        char peer[INET_ADDRSTRLEN] = "?";
        inet_ntop(AF_INET, &from.sin_addr, peer, sizeof(peer));
        switch (dbg_cmd_classify(b[0])) {
        case DBG_CMD_STATUS:
            printf("board: debug status from %s: mcs %d, throughput %d, connected %d, relay %d\n",
                   peer, radio_mcs(), radio_throughput(), radio_connected(), radio_relay_mode());
            break;
        case DBG_CMD_BITRATE:
            if (n >= 3) {
                printf("board: debug bitrate %d from %s\n", b[1] | b[2] << 8, peer);
                video_set_bitrate(b[1] | b[2] << 8);
            } else {
                printf("board: debug bitrate from %s ignored: %d byte(s), needs 3\n", peer, n);
            }
            break;
        case DBG_CMD_PAIR:
            printf("board: debug pairing asked for from %s\n", peer);
            manu_trig = 1;
            break;
        case DBG_CMD_UNKNOWN:
            unknown++;
            if (dbg_unknown_should_log(unknown))
                printf("board: debug command 0x%02x from %s not handled (%lu unknown so far)\n",
                       b[0], peer, unknown);
            break;
        }
    }
    return NULL;
}

int board_start(void) {
    // Run 51: bridge mode is saved across reboots (fpvos-usb) and takes
    // the radio chip from the link - a unit that will not link may be
    // saved in bridge, with nothing in this log saying so.
    {
        char text[32] = "";
        FILE *f = fopen("/persist/fpvos/usb-saved-mode", "r");
        if (f) { if (!fgets(text, sizeof(text), f)) text[0] = 0; fclose(f); }
        printf("board: USB saved mode %s%s\n", usb_saved_bridge(text) ? "bridge" : "normal",
               usb_saved_bridge(text) ? " (radio chip on USB, no link until normal)" : "");
    }
    pthread_t t;
    if (pthread_create(&t, NULL, key_thread, NULL)) return -1;
    pthread_detach(t);
    if (pthread_create(&t, NULL, led_thread, NULL)) return -1;
    pthread_detach(t);
    if (pthread_create(&t, NULL, dbg_thread, NULL)) return -1;
    pthread_detach(t);
    return 0;
}
