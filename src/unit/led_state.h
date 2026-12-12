// Air LED state (run 51): the pure priority core of board.c's LED
// thread, so each change is named in the log and the table is
// host-pinned. Behaviour identical to the inline if-chain it replaced;
// only the naming is new. First matching state wins.
#ifndef LED_STATE_H
#define LED_STATE_H

enum led_state {
    LED_RADIO_FAILED,   // 2 s red blinking, 1 s dark, 1 s green
    LED_CPU_HOT,        // red and green alternating, 200 ms
    LED_PAIRING,        // solid red
    LED_CAMERA_FAILED,  // red blinking 500 ms
    LED_NO_LINK,        // green blinking 200 ms
    LED_STALLED,        // green blinking 1 s
    LED_OK              // solid green
};

static inline enum led_state led_state_decide(int radio_init_failed, int cpu_hot,
                                              int pairing, int camera_failed,
                                              int down, int stalled) {
    if (radio_init_failed) return LED_RADIO_FAILED;
    if (cpu_hot) return LED_CPU_HOT;
    if (pairing) return LED_PAIRING;
    if (camera_failed) return LED_CAMERA_FAILED;
    if (down) return LED_NO_LINK;
    if (stalled) return LED_STALLED;
    return LED_OK;
}

static inline const char *led_state_name(enum led_state s) {
    switch (s) {
    case LED_RADIO_FAILED: return "radio init failed (red blink, dark, green)";
    case LED_CPU_HOT: return "SoC over 90 C (red/green alternating)";
    case LED_PAIRING: return "pairing (solid red)";
    case LED_CAMERA_FAILED: return "no camera (red blink)";
    case LED_NO_LINK: return "no link (green blink fast)";
    case LED_STALLED: return "encoder stalled (green blink slow)";
    case LED_OK: return "linked (solid green)";
    }
    return "unknown";
}

// The saved USB mode (fpvos-usb's SAVED_MODE file, run 51): bridge
// survives a reboot and takes the radio chip from the link, so a unit
// that will not link may simply be saved in bridge. Anything but the
// word bridge - no file included - boots normal.
static inline int usb_saved_bridge(const char *text) {
    return text && text[0] == 'b' && text[1] == 'r' && text[2] == 'i' &&
           text[3] == 'd' && text[4] == 'g' && text[5] == 'e' &&
           (text[6] == '\0' || text[6] == '\n' || text[6] == '\r' || text[6] == ' ');
}

#endif
