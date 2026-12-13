// nucleo_gps — GNSS (ATGM336H @ AT6668 on the Cap LoRa-1262) over UART2, NMEA 0183.
// See include/nucleo_gps.h. HOST wiring on the ADV EXT header: the module's GPS_TX
// lands on host RX = GPIO15, GPS_RX on host TX = GPIO13 (115200 8N1).
#include "nucleo_gps.h"
#include "nucleo_extdisp.h"   // nucleo_extdisp_active(): EXT display may own G13/G15
#include "nucleo_board.h"     // NUCLEO_SD_MOUNT
#include "nucleo_storage.h"   // mounted check for the CSV log
#include <sys/stat.h>         // mkdir/stat for /data/gps
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "nucleo_gps";

#define GPS_UART        UART_NUM_2
#define GPS_PIN_TX      13
#define GPS_PIN_RX      15
#define GPS_MAX_SATS    48
#define GPS_LINE_MAX    192

static nucleo_gps_state_t s_st;
static nucleo_gps_sat_t   s_sats[GPS_MAX_SATS];
static int                s_nsats;
static int64_t            s_last_ms;      // esp_timer ms of the last valid sentence (0 = never)
static SemaphoreHandle_t  s_lock;
static bool               s_started;

// ---- satellite CSV log (see nucleo_gps_csv_status_t in the header) ------------------------------
static bool               s_csv_enabled = true;
static int                s_csv_interval_s = 10;
static uint32_t           s_csv_rows;
static char               s_csv_path[64] = "";
static SemaphoreHandle_t  s_csv_wake;   // given by csv_set to re-time the loop at once

static void csv_write_pass(void)
{
    if (!nucleo_storage_info()->mounted) return;
    nucleo_gps_state_t st;
    if (!nucleo_gps_get(&st) || !st.present) return;      // no live sentences: nothing to log
    nucleo_gps_sat_t sats[GPS_MAX_SATS];
    int ns = nucleo_gps_sats(sats, GPS_MAX_SATS);

    char path[64];
    if (st.fix && st.year >= 2024)
        snprintf(path, sizeof(path), NUCLEO_SD_MOUNT "/data/gps/satlog-%04d%02d%02d.csv", st.year, st.month, st.day);
    else
        snprintf(path, sizeof(path), NUCLEO_SD_MOUNT "/data/gps/satlog-boot.csv");

    mkdir(NUCLEO_SD_MOUNT "/data", 0775);
    mkdir(NUCLEO_SD_MOUNT "/data/gps", 0775);

    struct stat sb;
    bool exists = stat(path, &sb) == 0;
    if (exists && sb.st_size > 8 * 1024 * 1024) {   // rotate: keep one previous file
        char bak[80];
        snprintf(bak, sizeof(bak), "%s.1", path);
        remove(bak);
        rename(path, bak);
        exists = false;
        ESP_LOGW(TAG, "satlog rotated at %.1f MB -> %s", sb.st_size / 1048576.0, bak);
    }
    FILE *f = fopen(path, "a");
    if (!f) return;
    if (!exists)
        fputs("utc,sys,prn,elev_deg,azim_deg,snr_dbhz,used,fix,lat,lon,alt_m,sats_used,sats_view,hdop,speed_kmh,course_deg\n", f);
    char utc[24];
    snprintf(utc, sizeof(utc), "%04d-%02d-%02dT%02d:%02d:%02dZ", st.year, st.month, st.day, st.hour, st.min, st.sec);
    if (ns == 0) {
        fprintf(f, "%s,-,0,0,0,0,0,%d,%.7f,%.7f,%.1f,%d,%d,%.1f,%.1f,%.0f\n", utc, st.fix ? 1 : 0,
                st.lat_deg, st.lon_deg, (double)st.alt_m, st.sats_used, st.sats_view,
                (double)st.hdop, (double)st.speed_kmh, (double)st.course_deg);
        s_csv_rows++;
    } else {
        for (int i = 0; i < ns; i++) {
            fprintf(f, "%s,%s,%d,%d,%d,%d,%d,%d,%.7f,%.7f,%.1f,%d,%d,%.1f,%.1f,%.0f\n", utc,
                    sats[i].sys, sats[i].prn, sats[i].elev, sats[i].azim, sats[i].snr, sats[i].used ? 1 : 0,
                    st.fix ? 1 : 0, st.lat_deg, st.lon_deg, (double)st.alt_m, st.sats_used, st.sats_view,
                    (double)st.hdop, (double)st.speed_kmh, (double)st.course_deg);
            s_csv_rows++;
        }
    }
    fclose(f);   // flush to the SD every epoch: a power cut loses at most one interval
    snprintf(s_csv_path, sizeof(s_csv_path), "%s", path);
}

static void csv_task(void *arg)
{
    (void)arg;
    while (1) {
        xSemaphoreTake(s_csv_wake, pdMS_TO_TICKS(s_csv_interval_s * 1000));   // timeout = due; wake = reconfigured
        if (s_csv_enabled) csv_write_pass();
    }
}

void nucleo_gps_csv_status(nucleo_gps_csv_status_t *out)
{
    if (!out) return;
    out->enabled = s_csv_enabled;
    out->interval_s = s_csv_interval_s;
    out->rows = s_csv_rows;
    snprintf(out->path, sizeof(out->path), "%s", s_csv_path);
}

esp_err_t nucleo_gps_csv_set(bool enabled, int interval_s)
{
    s_csv_enabled = enabled;
    if (interval_s > 0) {
        if (interval_s < 1) interval_s = 1;
        if (interval_s > 3600) interval_s = 3600;
        s_csv_interval_s = interval_s;
    }
    if (s_csv_wake) xSemaphoreGive(s_csv_wake);
    return ESP_OK;
}

// ---- small parse helpers ---------------------------------------------------------------------------
static int hexv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
static bool cksum_ok(const char *line)
{
    const char *star = strchr(line, '*');
    if (!star || star[1] == 0 || star[2] == 0) return false;
    int want = hexv(star[1]) * 16 + hexv(star[2]);
    if (want < 0) return false;
    uint8_t x = 0;
    for (const char *p = line + 1; p < star; p++) x ^= (uint8_t)*p;
    return x == want;
}
// "ddmm.mmmm" / "dddmm.mmmm" -> decimal degrees (sign applied by caller)
static double coord(const char *v)
{
    if (!v || !*v) return 0;
    double raw = atof(v);
    int deg = (int)(raw / 100.0);
    double mins = raw - deg * 100.0;
    return deg + mins / 60.0;
}
static void sat_put(const char *sys, int prn, int elev, int azim, int snr)
{
    for (int i = 0; i < s_nsats; i++)
        if (!strncmp(s_sats[i].sys, sys, 2) && s_sats[i].prn == prn) {
            s_sats[i].elev = (int16_t)elev; s_sats[i].azim = (int16_t)azim;
            s_sats[i].snr = (uint8_t)(snr < 0 ? 0 : snr > 99 ? 99 : snr);
            return;
        }
    if (s_nsats >= GPS_MAX_SATS) return;
    nucleo_gps_sat_t *s = &s_sats[s_nsats++];
    memset(s, 0, sizeof(*s));
    s->sys[0] = sys[0]; s->sys[1] = sys[1]; s->sys[2] = 0;
    s->prn = (uint8_t)prn; s->elev = (int16_t)elev; s->azim = (int16_t)azim;
    s->snr = (uint8_t)(snr < 0 ? 0 : snr > 99 ? 99 : snr);
}
static void sat_drop_sys(const char *sys)
{
    int w = 0;
    for (int i = 0; i < s_nsats; i++)
        if (strncmp(s_sats[i].sys, sys, 2)) s_sats[w++] = s_sats[i];
    s_nsats = w;
}

// Split the sentence (mutable copy) on commas; token[0] = "$GNGGA" style head.
static int split(char *line, char **tok, int max)
{
    char *star = strchr(line, '*');
    if (star) *star = 0;
    int n = 0;
    tok[n++] = line;
    for (char *p = line; *p && n < max; p++)
        if (*p == ',') { *p = 0; tok[n++] = p + 1; }
    return n;
}
#define T(i) ((i) < n && tok[i] ? tok[i] : "")

static void parse_line(char *line)
{
    if (!cksum_ok(line)) return;
    char *tok[24];
    int n = split(line, tok, 24);
    if (n < 3 || tok[0][0] != '$') return;
    const char *head = tok[0] + 1;                 // "GNGGA" / "GPRMC" / "GLGSV" ...
    if (strlen(head) < 5) return;
    const char *type = head + 2;
    char sys[3] = { head[0], head[1], 0 };

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.sentences++;
    s_last_ms = esp_timer_get_time() / 1000;

    if (!strcmp(type, "GGA") && n >= 10) {
        int q = atoi(T(6));
        if (q > 0) {
            s_st.fix = true; s_st.fix_quality = q;
            s_st.lat_deg = coord(T(2)); if (T(3)[0] == 'S') s_st.lat_deg = -s_st.lat_deg;
            s_st.lon_deg = coord(T(4)); if (T(5)[0] == 'W') s_st.lon_deg = -s_st.lon_deg;
            s_st.alt_m = (float)atof(T(9));
        } else { s_st.fix = false; s_st.fix_quality = 0; }
        s_st.sats_used = atoi(T(7));
        s_st.hdop = (float)atof(T(8));
    } else if (!strcmp(type, "RMC") && n >= 10) {
        const char *t = T(1);
        if (strlen(t) >= 6) {
            s_st.hour = atoi(t); s_st.min = atoi(t + 2); s_st.sec = atoi(t + 4);
        }
        if (T(2)[0] == 'A') {
            s_st.fix = true;
            s_st.lat_deg = coord(T(3)); if (T(4)[0] == 'S') s_st.lat_deg = -s_st.lat_deg;
            s_st.lon_deg = coord(T(5)); if (T(6)[0] == 'W') s_st.lon_deg = -s_st.lon_deg;
            s_st.speed_kmh = (float)(atof(T(7)) * 1.852);
            s_st.course_deg = (float)atof(T(8));
        }
        const char *d = T(9);   // ddmmyy: fixed 2-digit fields (atoi() would read the whole token)
        if (strlen(d) >= 6) {
            int dd = (d[0] - '0') * 10 + (d[1] - '0');
            int mm = (d[2] - '0') * 10 + (d[3] - '0');
            int yy = (d[4] - '0') * 10 + (d[5] - '0');
            s_st.day = dd; s_st.month = mm; s_st.year = (yy >= 80 ? 1900 : 2000) + yy;
        }
    } else if (!strcmp(type, "GSA") && n >= 18) {
        // tokens 3..14 = PRNs in use; then PDOP/HDOP/VDOP
        for (int i = 0; i < s_nsats; i++) s_sats[i].used = false;
        for (int k = 3; k <= 14; k++) {
            int prn = atoi(T(k));
            if (!prn) continue;
            for (int i = 0; i < s_nsats; i++)
                if (s_sats[i].prn == prn && (!strncmp(s_sats[i].sys, sys, 2) || !strcmp(sys, "GN"))) s_sats[i].used = true;
        }
        s_st.pdop = (float)atof(T(15)); s_st.hdop = (float)atof(T(16)); s_st.vdop = (float)atof(T(17));
    } else if (!strcmp(type, "GSV") && n >= 5) {
        if (atoi(T(2)) == 1) sat_drop_sys(sys);    // first message of a new cycle for this system
        for (int k = 4; k + 3 < n; k += 4) {
            int prn = atoi(T(k));
            if (!prn) continue;
            sat_put(sys, prn, atoi(T(k + 1)), atoi(T(k + 2)), atoi(T(k + 3)));
        }
        s_st.sats_view = s_nsats;
    }
    xSemaphoreGive(s_lock);
}

static void gps_task(void *arg)
{
    (void)arg;
    char line[GPS_LINE_MAX];
    int len = 0;
    uint8_t buf[128];
    while (1) {
        int r = uart_read_bytes(GPS_UART, buf, sizeof(buf), pdMS_TO_TICKS(500));
        if (r <= 0) continue;
        for (int i = 0; i < r; i++) {
            char c = (char)buf[i];
            if (c == '\n' || c == '\r') {
                if (len > 4) { line[len] = 0; parse_line(line); }
                len = 0;
            } else if (len < GPS_LINE_MAX - 1) {
                line[len++] = c;
            } else len = 0;                        // overlong garbage: resync at next newline
        }
    }
}

esp_err_t nucleo_gps_send_raw(const char *line)
{
    if (!s_started || !line) return ESP_ERR_INVALID_STATE;
    char buf[160];
    size_t n = strlen(line);
    if (n > sizeof(buf) - 3) n = sizeof(buf) - 3;
    memcpy(buf, line, n);
    if (n < 2 || buf[n - 2] != '\r' || buf[n - 1] != '\n') {
        buf[n++] = '\r';
        buf[n++] = '\n';
    }
    return uart_write_bytes(GPS_UART, buf, n) == (int)n ? ESP_OK : ESP_FAIL;
}

esp_err_t nucleo_gps_restart(int mode)   // CASIC $PCAS10: 0 hot, 1 warm, 3 cold
{
    if (mode != 0 && mode != 1 && mode != 3) return ESP_ERR_INVALID_ARG;
    char body[16];
    snprintf(body, sizeof(body), "PCAS10,%d", mode);
    uint8_t x = 0;
    for (const char *p = body; *p; p++) x ^= (uint8_t)*p;
    char line[24];
    snprintf(line, sizeof(line), "$%s*%02X", body, x);
    return nucleo_gps_send_raw(line);
}

esp_err_t nucleo_gps_init(void)
{
    if (s_started) return ESP_OK;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (nucleo_extdisp_active()) {
        ESP_LOGW(TAG, "EXT external display owns G13/G15 - GNSS UART not started");
        return ESP_ERR_INVALID_STATE;
    }
    uart_config_t cfg = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0, .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t e = uart_driver_install(GPS_UART, 2048, 0, 0, NULL, 0);
    if (e == ESP_OK) {
        e = uart_param_config(GPS_UART, &cfg);
        if (e == ESP_OK) e = uart_set_pin(GPS_UART, GPS_PIN_TX, GPS_PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (e != ESP_OK) { ESP_LOGW(TAG, "UART2 init failed: %s", esp_err_to_name(e)); return e; }
    if (xTaskCreate(gps_task, "nucleo_gps", 4096, NULL, 5, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    if (!s_csv_wake) s_csv_wake = xSemaphoreCreateBinary();
    if (s_csv_wake) xTaskCreate(csv_task, "nucleogpscsv", 4096, NULL, 3, NULL);   // best-effort
    s_started = true;
    ESP_LOGI(TAG, "GNSS UART2 up (TX G%d / RX G%d, 115200)", GPS_PIN_TX, GPS_PIN_RX);
    return ESP_OK;
}

bool nucleo_gps_get(nucleo_gps_state_t *out)
{
    if (!out) return false;
    if (!s_lock) { memset(out, 0, sizeof(*out)); return false; }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_st;
    out->sats_view = s_nsats;
    int64_t now = esp_timer_get_time() / 1000;
    out->age_ms = s_last_ms ? (uint32_t)(now - s_last_ms) : 0xFFFFFFFFu;
    out->present = s_last_ms && (now - s_last_ms < 3000);
    bool ever = s_last_ms != 0;
    xSemaphoreGive(s_lock);
    return ever;
}

int nucleo_gps_sats(nucleo_gps_sat_t *out, int max)
{
    if (!out || max <= 0 || !s_lock) return 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int m = s_nsats < max ? s_nsats : max;
    memcpy(out, s_sats, (size_t)m * sizeof(nucleo_gps_sat_t));
    xSemaphoreGive(s_lock);
    return m;
}

// ---- HTTP: GET /api/gps ----------------------------------------------------------------------------
static esp_err_t gps_http_handler(httpd_req_t *req)
{
    nucleo_gps_state_t st;
    bool ever = nucleo_gps_get(&st);
    nucleo_gps_sat_t sats[16];
    int ns = nucleo_gps_sats(sats, 16);
    char body[1536];
    int o = snprintf(body, sizeof(body),
        "{\"seen\":%s,\"present\":%s,\"fix\":%s,\"quality\":%d,\"lat\":%.7f,\"lon\":%.7f,\"alt_m\":%.1f,"
        "\"speed_kmh\":%.1f,\"course\":%.1f,\"sats_used\":%d,\"sats_view\":%d,\"hdop\":%.1f,\"pdop\":%.1f,\"vdop\":%.1f,"
        "\"utc\":\"%04d-%02d-%02dT%02d:%02d:%02dZ\",\"sentences\":%lu,\"age_ms\":%lu,\"sats\":[",
        ever ? "true" : "false", st.present ? "true" : "false", st.fix ? "true" : "false", st.fix_quality,
        st.lat_deg, st.lon_deg, (double)st.alt_m, (double)st.speed_kmh, (double)st.course_deg,
        st.sats_used, st.sats_view, (double)st.hdop, (double)st.pdop, (double)st.vdop,
        st.year, st.month, st.day, st.hour, st.min, st.sec,
        (unsigned long)st.sentences, (unsigned long)st.age_ms);
    for (int i = 0; i < ns && o < (int)sizeof(body) - 80; i++)
        o += snprintf(body + o, sizeof(body) - o, "%s{\"sys\":\"%s\",\"prn\":%d,\"elev\":%d,\"azim\":%d,\"snr\":%d,\"used\":%s}",
                      i ? "," : "", sats[i].sys, sats[i].prn, sats[i].elev, sats[i].azim, sats[i].snr,
                      sats[i].used ? "true" : "false");
    {
        nucleo_gps_csv_status_t cs;
        nucleo_gps_csv_status(&cs);
        snprintf(body + o, sizeof(body) - o, "],\"csv\":{\"enabled\":%s,\"interval_s\":%d,\"rows\":%lu,\"path\":\"%s\"}}",
                 cs.enabled ? "true" : "false", cs.interval_s, (unsigned long)cs.rows, cs.path);
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t gps_log_post(httpd_req_t *req)
{
    nucleo_gps_csv_status_t cs;
    nucleo_gps_csv_status(&cs);
    bool en = cs.enabled;
    int iv = cs.interval_s;
    char q[64] = { 0 };
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char v[16] = { 0 };
        if (httpd_query_key_value(q, "enabled", v, sizeof(v)) == ESP_OK) en = atoi(v) != 0;
        if (httpd_query_key_value(q, "interval_s", v, sizeof(v)) == ESP_OK) iv = atoi(v);
    }
    nucleo_gps_csv_set(en, iv);
    nucleo_gps_csv_status(&cs);
    char b[160];
    snprintf(b, sizeof(b), "{\"enabled\":%s,\"interval_s\":%d,\"rows\":%lu,\"path\":\"%s\"}",
             cs.enabled ? "true" : "false", cs.interval_s, (unsigned long)cs.rows, cs.path);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, b);
}

esp_err_t nucleo_gps_register(httpd_handle_t server)
{
    httpd_uri_t routes[] = {
        { .uri = "/api/gps",     .method = HTTP_GET,  .handler = gps_http_handler, .user_ctx = NULL },
        { .uri = "/api/gps/log", .method = HTTP_POST, .handler = gps_log_post,     .user_ctx = NULL },
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++)
        httpd_register_uri_handler(server, &routes[i]);
    return ESP_OK;
}
