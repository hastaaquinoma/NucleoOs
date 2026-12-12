// nucleo_led — the StampS3 module's single WS2812 RGB LED (data on GPIO21).
//
// Present on both Cardputer boards (it lives on the Stamp core module, not the
// carrier). On the StampS3A (ADV / v1.1) its VDD shares the LCD backlight
// power switch (GPIO38): the LED is only powered while the backlight is on,
// and dimming the backlight dims it too — so a lit LED implies a lit panel.
// Driven via RMT TX (copy encoder, hand-built WS2812 symbols), one channel,
// 10 MHz resolution — same arrangement as nucleo_ir.
#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Create the RMT channel on GPIO21 (idempotent, lazy — nothing runs at boot).
esp_err_t nucleo_led_init(void);

// Show a colour (0..255 per channel). Lazily initialises. No-op on failure.
void nucleo_led_rgb(uint8_t r, uint8_t g, uint8_t b);

// Send the all-zero frame (LED dark). No-op if never initialised.
void nucleo_led_off(void);

// True once the RMT channel exists (i.e. the LED has been driven at least once).
bool nucleo_led_present(void);

#ifdef __cplusplus
}
#endif
