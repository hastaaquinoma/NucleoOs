// nucleo_gpio — see nucleo_gpio.h. Thin, stateless (except the lazy Grove I2C bus), allowlist-guarded
// GPIO + I2C over /api/gpio*.
#include "nucleo_gpio.h"
#include "nucleo_auth.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Board predicates owned by nucleo_ui (extern: a REQUIRES on nucleo_ui could cycle,
// same arrangement nucleo_httpd uses for extdisp state).
extern bool nucleo_ui_is_adv(void);
extern bool nucleo_extdisp_active(void);

// SAFE PIN ALLOWLIST — only user-accessible pins. Writing is the most dangerous, so it is the
// tightest set; reading allows the side button too. Everything else (SD, internal display,
// ADV internal I2C G8/G9, speaker/mic, IR LED on 44, strapping/flash pins) is rejected with
// 403. The ADV EXT header's free GPIOs {3,4,5,6,13,15} are also writable/readable, but ONLY
// on a Cardputer ADV with NO external display attached/active: on the original those pins
// scan the keyboard matrix, and with the extdisp panel live they drive its CS/DC/RST — in
// both cases touching them would corrupt the owner. Override the Grove set at build time
// with -DNUCLEO_GPIO_WRITE_PINS / -DNUCLEO_GPIO_READ_PINS.
#ifndef NUCLEO_GPIO_WRITE_PINS
#define NUCLEO_GPIO_WRITE_PINS { 1, 2 }       // Grove G1 (GPIO1), G2 (GPIO2)
#endif
#ifndef NUCLEO_GPIO_READ_PINS
#define NUCLEO_GPIO_READ_PINS  { 0, 1, 2 }     // + GPIO0 (BtnA/G0) for reads
#endif

static const int WRITE_OK[] = NUCLEO_GPIO_WRITE_PINS;
static const int READ_OK[]  = NUCLEO_GPIO_READ_PINS;
static const int EXT_PINS[] = { 3, 4, 5, 6, 13, 15 };   // ADV EXT 2x7 free GPIOs (docs/external-display.md)

static bool in_list(const int *list, int n, int pin)
{
    for (int i = 0; i < n; i++) if (list[i] == pin) return true;
    return false;
}

// EXT pins are user GPIO only when nobody else owns them (see header comment above).
static bool ext_allowed(int pin)
{
    return in_list(EXT_PINS, (int)(sizeof EXT_PINS / sizeof EXT_PINS[0]), pin)
        && nucleo_ui_is_adv() && !nucleo_extdisp_active();
}

static bool write_allowed(int pin)
{
    return in_list(WRITE_OK, (int)(sizeof WRITE_OK / sizeof WRITE_OK[0]), pin) || ext_allowed(pin);
}

static bool read_allowed(int pin)
{
    return in_list(READ_OK, (int)(sizeof READ_OK / sizeof READ_OK[0]), pin) || ext_allowed(pin);
}

// ---- Grove I2C ---------------------------------------------------------------------------
// The HY2.0-4P Grove port (G2 = SDA, G1 = SCL) as a generic 100 kHz I2C bus, created lazily
// on the first /api/gpio/i2c* call. Once it exists it owns G1/G2: plain GPIO writes/reads on
// those pins are refused (409) so a stray /api/gpio call cannot wedge the bus mid-transfer.
// (The W5500 Ethernet app also uses G1 as its CS inside exclusive mode — don't mix the two;
// a power cycle clears the bus.)
static i2c_master_bus_handle_t s_grove;

static esp_err_t grove_ensure(void)
{
    if (s_grove) return ESP_OK;
    i2c_master_bus_config_t bc = {
        .i2c_port = -1,                       // auto-pick a free port
        .sda_io_num = 2, .scl_io_num = 1,     // Grove: G2=SDA, G1=SCL
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .trans_queue_depth = 0,
        .flags = { .enable_internal_pullup = true },
    };
    esp_err_t e = i2c_new_master_bus(&bc, &s_grove);
    if (e != ESP_OK) s_grove = NULL;
    return e;
}

static bool grove_owns(int pin) { return s_grove && (pin == 1 || pin == 2); }

static esp_err_t json(httpd_req_t *req, const char *status, const char *body) {
    httpd_resp_set_type(req, "application/json");
    if (status) httpd_resp_set_status(req, status);
    httpd_resp_sendstr(req, body);
    return ESP_OK;
}

// POST /api/gpio  {"pin":2,"value":1,"mode":"out"}  -> set a pin level (auth-gated).
static esp_err_t gpio_post(httpd_req_t *req) {
    NUCLEO_AUTH_GUARD(req);
    int len = req->content_len;
    if (len <= 0 || len > 256) return json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"body\"}");
    char buf[257]; int got = 0, r;
    while (got < len) { r = httpd_req_recv(req, buf + got, len - got); if (r <= 0) break; got += r; }
    buf[got > 0 ? got : 0] = 0;
    cJSON *j = cJSON_Parse(buf);
    if (!j) return json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"body\"}");
    cJSON *jp = cJSON_GetObjectItem(j, "pin");
    cJSON *jv = cJSON_GetObjectItem(j, "value");
    int pin = cJSON_IsNumber(jp) ? jp->valueint : -1;
    int val = cJSON_IsNumber(jv) ? (jv->valueint ? 1 : 0) : 0;
    cJSON_Delete(j);
    if (pin < 0) return json(req, "403 Forbidden", "{\"ok\":false,\"err\":\"pin\"}");
    if (grove_owns(pin)) return json(req, "409 Conflict", "{\"ok\":false,\"err\":\"pin owned by Grove I2C bus\"}");
    if (!write_allowed(pin))
        return json(req, "403 Forbidden", "{\"ok\":false,\"err\":\"pin not writable (safe allowlist)\"}");

    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)pin, val);
    char out[64]; snprintf(out, sizeof out, "{\"ok\":true,\"pin\":%d,\"value\":%d}", pin, val);
    return json(req, NULL, out);
}

// GET /api/gpio?pin=N -> read a pin level. Paired only: the read switches the pin to INPUT, so an
// unpaired client could otherwise release any output a paired session (or an app) is driving.
static esp_err_t gpio_get(httpd_req_t *req) {
    NUCLEO_AUTH_GUARD(req);
    char q[64] = { 0 }, pins[12] = { 0 };
    if (httpd_req_get_url_query_len(req) == 0 ||
        httpd_req_get_url_query_str(req, q, sizeof q) != ESP_OK ||
        httpd_query_key_value(q, "pin", pins, sizeof pins) != ESP_OK)
        return json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"body\"}");
    int pin = atoi(pins);
    if (grove_owns(pin)) return json(req, "409 Conflict", "{\"ok\":false,\"err\":\"pin owned by Grove I2C bus\"}");
    if (!read_allowed(pin))
        return json(req, "403 Forbidden", "{\"ok\":false,\"err\":\"pin not readable (safe allowlist)\"}");
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
    int v = gpio_get_level((gpio_num_t)pin);
    char out[64]; snprintf(out, sizeof out, "{\"ok\":true,\"pin\":%d,\"value\":%d}", pin, v);
    return json(req, NULL, out);
}

// GET /api/gpio/i2cscan -> {"ok":true,"devices":[72,104,...]} (7-bit addrs that ACK).
static esp_err_t gpio_i2cscan(httpd_req_t *req) {
    NUCLEO_AUTH_GUARD(req);
    if (grove_ensure() != ESP_OK)
        return json(req, "500 Internal Server Error", "{\"ok\":false,\"err\":\"i2c bus create failed\"}");
    cJSON *root = cJSON_CreateObject();
    cJSON *devs = cJSON_AddArrayToObject(root, "devices");
    for (int a = 0x08; a <= 0x77; a++)
        if (i2c_master_probe(s_grove, (uint8_t)a, 20) == ESP_OK)
            cJSON_AddItemToArray(devs, cJSON_CreateNumber(a));
    cJSON_AddBoolToObject(root, "ok", true);
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    esp_err_t e = json(req, NULL, out ? out : "{\"ok\":false}");
    free(out);
    return e;
}

// POST /api/gpio/i2c  {"addr":72,"write":[1,2],"read":4}
//   write bytes first (any length 0..32), then read `read` bytes (0..32, default 0).
//   When both are given the pair runs as one repeated-start transaction
//   (register-read pattern). Response: {"ok":true,"read":[..]}.
static esp_err_t gpio_i2c(httpd_req_t *req) {
    NUCLEO_AUTH_GUARD(req);
    int len = req->content_len;
    if (len <= 0 || len > 512) return json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"body\"}");
    char buf[513]; int got = 0, r;
    while (got < len) { r = httpd_req_recv(req, buf + got, len - got); if (r <= 0) break; got += r; }
    buf[got > 0 ? got : 0] = 0;
    cJSON *j = cJSON_Parse(buf);
    if (!j) return json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"body\"}");
    cJSON *ja = cJSON_GetObjectItem(j, "addr");
    cJSON *jw = cJSON_GetObjectItem(j, "write");
    cJSON *jr = cJSON_GetObjectItem(j, "read");
    int addr = cJSON_IsNumber(ja) ? ja->valueint : -1;
    int want_read = cJSON_IsNumber(jr) ? jr->valueint : 0;
    uint8_t wbuf[32]; int wlen = 0;
    if (cJSON_IsArray(jw)) {
        cJSON *it;
        cJSON_ArrayForEach(it, jw) {
            if (wlen < (int)sizeof wbuf && cJSON_IsNumber(it)) wbuf[wlen++] = (uint8_t)it->valueint;
        }
    }
    cJSON_Delete(j);
    if (addr < 0x08 || addr > 0x77 || want_read < 0 || want_read > 32 || (!wlen && !want_read))
        return json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"addr/write/read\"}");
    if (grove_ensure() != ESP_OK)
        return json(req, "500 Internal Server Error", "{\"ok\":false,\"err\":\"i2c bus create failed\"}");

    i2c_device_config_t dc = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                               .device_address = (uint8_t)addr, .scl_speed_hz = 100000 };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(s_grove, &dc, &dev) != ESP_OK)
        return json(req, "500 Internal Server Error", "{\"ok\":false,\"err\":\"add device\"}");
    uint8_t rbuf[32];
    esp_err_t e;
    if (wlen && want_read)      e = i2c_master_transmit_receive(dev, wbuf, (size_t)wlen, rbuf, (size_t)want_read, 100);
    else if (wlen)             e = i2c_master_transmit(dev, wbuf, (size_t)wlen, 100);
    else                       e = i2c_master_receive(dev, rbuf, (size_t)want_read, 100);
    i2c_master_bus_rm_device(dev);
    if (e != ESP_OK)
        return json(req, "502 Bad Gateway", "{\"ok\":false,\"err\":\"i2c nack\"}");

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "read");
    for (int i = 0; i < want_read; i++) cJSON_AddItemToArray(arr, cJSON_CreateNumber(rbuf[i]));
    cJSON_AddBoolToObject(root, "ok", true);
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    e = json(req, NULL, out ? out : "{\"ok\":false}");
    free(out);
    return e;
}

esp_err_t nucleo_gpio_register(httpd_handle_t server) {
    httpd_uri_t routes[] = {
        { .uri = "/api/gpio", .method = HTTP_POST, .handler = gpio_post },
        { .uri = "/api/gpio", .method = HTTP_GET,  .handler = gpio_get },
        { .uri = "/api/gpio/i2cscan", .method = HTTP_GET,  .handler = gpio_i2cscan },
        { .uri = "/api/gpio/i2c",     .method = HTTP_POST, .handler = gpio_i2c },
    };
    for (size_t i = 0; i < sizeof routes / sizeof routes[0]; i++)
        httpd_register_uri_handler(server, &routes[i]);
    return ESP_OK;
}
