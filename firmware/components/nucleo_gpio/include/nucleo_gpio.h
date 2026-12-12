// nucleo_gpio — raw GPIO pin control over HTTP, the most basic "scriptable" hardware primitive.
//
// Exposes /api/gpio so a browser automation (nucleo-run.js os.hw.gpio.*) or the LLM agent can drive
// a relay/LED/trigger on the Cardputer's Grove header (or, on the ADV with no external display
// active, an EXT-header pin). Writes are restricted to a SAFE PIN ALLOWLIST (the user-accessible
// Grove/EXT pins) so a runaway script can never toggle a flash/display/strapping pin and brick
// the board. Also exposes the Grove port as a generic I2C bus: GET /api/gpio/i2cscan and
// POST /api/gpio/i2c {addr,write,read} (bus created lazily on first use; once up it owns
// G1/G2 and plain GPIO on them is refused). Tiny: no task; the only state is the optional
// Grove bus handle. This is the RAM-frugal answer to "on-device scripting" — the logic runs
// in the browser/agent; the firmware only flips the pin / moves the bytes.
#pragma once
#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

// Register /api/gpio (GET read ?pin=N, POST write {pin,value,mode}) on the HTTP server.
esp_err_t nucleo_gpio_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif
