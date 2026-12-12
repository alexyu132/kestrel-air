#include <string.h>

#include "unit/led_state.h"
#include "check.h"

void test_led(void) {
    // Priority: first matching state wins, in board.c's order.
    CHECK(led_state_decide(1,1,1,1,1,1) == LED_RADIO_FAILED);
    CHECK(led_state_decide(0,1,1,1,1,1) == LED_CPU_HOT);
    CHECK(led_state_decide(0,0,1,1,1,1) == LED_PAIRING);
    CHECK(led_state_decide(0,0,0,1,1,1) == LED_CAMERA_FAILED);
    CHECK(led_state_decide(0,0,0,0,1,1) == LED_NO_LINK);
    CHECK(led_state_decide(0,0,0,0,0,1) == LED_STALLED);
    CHECK(led_state_decide(0,0,0,0,0,0) == LED_OK);
    // Every state has a distinct log name.
    CHECK(!strcmp(led_state_name(LED_OK), "linked (solid green)"));
    CHECK(!strcmp(led_state_name(LED_PAIRING), "pairing (solid red)"));
    CHECK(led_state_name(LED_RADIO_FAILED) != led_state_name(LED_CPU_HOT));
    // Saved USB mode: only the word bridge is bridge.
    CHECK(usb_saved_bridge("bridge"));
    CHECK(usb_saved_bridge("bridge\n"));
    CHECK(!usb_saved_bridge("normal"));
    CHECK(!usb_saved_bridge(""));
    CHECK(!usb_saved_bridge(0));
    CHECK(!usb_saved_bridge("bridgex"));
}
