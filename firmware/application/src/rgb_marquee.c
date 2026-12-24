#include "rgb_marquee.h"

/* MiixKey hardware does not populate ChameleonUltra slot/RGB LEDs (RGB_LIST_NUM = 0,
 * RGB_CTRL_NUM = 0), and P0.06 / P0.08 are routed to UARTE1 for the ESP32-P4 link.
 * Keep the public rgb_marquee API as clean no-op stubs for upstream callers. */

void rgb_marquee_init(void) {
}

void rgb_marquee_stop(void) {
}

// reset RGB state machines to force a refresh of the LED color
void rgb_marquee_reset(void) {
}

void rgb_marquee_usb_open_sweep(uint8_t color, uint8_t dir) {
    (void)color;
    (void)dir;
}

void rgb_marquee_usb_open_symmetric(uint8_t color) {
    (void)color;
}

void rgb_marquee_sweep_to(uint8_t color, uint8_t dir, uint8_t end) {
    (void)color;
    (void)dir;
    (void)end;
}

void rgb_marquee_slot_switch(uint8_t led_down, uint8_t color_led_down, uint8_t led_up, uint8_t color_led_up) {
    (void)led_down;
    (void)color_led_down;
    (void)led_up;
    (void)color_led_up;
}

void rgb_marquee_sweep_fade(uint8_t color, uint8_t dir, uint8_t end, uint8_t start_light, uint8_t stop_light) {
    (void)color;
    (void)dir;
    (void)end;
    (void)start_light;
    (void)stop_light;
}

void rgb_marquee_sweep_from_to(uint8_t color, uint8_t start, uint8_t stop) {
    (void)color;
    (void)start;
    (void)stop;
}

void rgb_marquee_usb_idle(void) {
}

void rgb_marquee_symmetric_out(uint8_t color, uint8_t slot) {
    (void)color;
    (void)slot;
}

void rgb_marquee_symmetric_in(uint8_t color, uint8_t slot) {
    (void)color;
    (void)slot;
}

/**
 * @brief Whether the current lighting effect enables
 *
 * @return true Make the state, flickering in the lighting effect
 * @return false The state is prohibited, in the state of ordinary card slot indicator
 */
bool rgb_marquee_is_enabled(void) {
    return false;
}
