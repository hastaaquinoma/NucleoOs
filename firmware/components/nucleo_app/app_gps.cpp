// GPS + LoRa — Cap LoRa-1262 (ADV EXT header): vector world map with the live
// position, a polar skyplot of the satellites in view (GPS/GLONASS/Galileo/BeiDou/
// QZSS from the ATGM336H GNSS), raw fix data, and an LoRa test page (SX1262:
// send a position packet / listen). TAB cycles views; ENTER on the LoRa view sends.
#include "nucleo_app.h"
#include "app_ui.h"
#include "launcher_theme.h"
#include "nucleo_i18n.h"
#include "nucleo_gps.h"
#include "nucleo_lora.h"
#include "nucleo_kbd.h"    // ADV system I2C bus (PI4IOE RF-switch enable)
#include "esp_timer.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_gfx.h"
#include "worldmap_data.h"

enum { V_MAP, V_SKY, V_DATA, V_LORA, V_COUNT };
static int s_view;
static int64_t s_last_draw_us;
static char s_lora_status[48] = "";
static char s_lora_last[64] = "";

static const char *view_name(int i)
{
    switch (i) {
        case V_MAP:  return TR5("Mappa", "Map", "Mapa", "Carte", "Karte");
        case V_SKY:  return TR5("Satelliti", "Satellites", "Satélites", "Satellites", "Satelliten");
        case V_DATA: return TR5("Dati", "Data", "Datos", "Donnees", "Daten");
        default:     return "LoRa";
    }
}
static unsigned short dim_color(unsigned short c, int pct)
{
    int r = ((c >> 11) & 31) * pct / 100, g = ((c >> 5) & 63) * pct / 100, b = (c & 31) * pct / 100;
    return (unsigned short)((r << 11) | (g << 5) | b);
}
static unsigned short sys_color(const char *sys)
{
    if (sys[0] == 'G' && sys[1] == 'P') return C_GREEN;
    if (sys[0] == 'G' && sys[1] == 'L') return C_BLUE;
    if (sys[0] == 'G' && sys[1] == 'A') return C_PURPLE;
    if (sys[0] == 'B') return C_YELLOW;
    if (sys[0] == 'G' && sys[1] == 'Q') return 0x07FF;   // cyan (no theme constant)
    return FG;
}

static void fmt_coord(double v, bool lat, char *b, size_t n)
{
    double a = v < 0 ? -v : v;
    int deg = (int)a;
    double mins = (a - deg) * 60.0;
    char hemi = lat ? (v < 0 ? 'S' : 'N') : (v < 0 ? 'W' : 'E');
    snprintf(b, n, "%d\xc2\xb0 %05.2f' %c", deg, mins, hemi);   // degree sign as UTF-8
}

static bool poll(void)
{
    // LoRa view: keep a short receive window open so packets show up live.
    if (s_view == V_LORA && nucleo_lora_present()) {
        uint8_t buf[255]; size_t n = 0; int rssi = 0, snr = 0;
        if (nucleo_lora_recv(buf, sizeof(buf), 90, &n, &rssi, &snr) == ESP_OK) {
            int o = snprintf(s_lora_last, sizeof(s_lora_last), "%d dBm SNR %.1f: ", rssi, snr / 10.0);
            for (size_t i = 0; i < n && o < (int)sizeof(s_lora_last) - 1; i++)
                s_lora_last[o++] = (buf[i] >= 32 && buf[i] < 127) ? (char)buf[i] : '.';
            s_lora_last[o] = 0;
            s_last_draw_us = 0;
            return true;
        }
    }
    if (!app_ui_frame_due(&s_last_draw_us, 2)) return false;   // ~2 fps refresh is plenty for GNSS
    return true;
}

// ---- views --------------------------------------------------------------------------------------
// World map palette (RGB565 literals): deep ocean, steel-blue land, pale coastline.
#define MAP_OCEAN 0x0866   // ~(10,30,55)
#define MAP_LAND  0x294E   // ~(45,80,115)
#define MAP_COAST 0xA3DD   // ~(160,195,235)
#define MAP_GRAT  0x10A8   // ~(18,44,70)

// Walk every coastline segment of the table once, invoking f(x1,y1,x2,y2) per segment.
// The table is lon/lat PAIRS separated by 0x7FFF sentinels: it must be consumed
// SEQUENTIALLY (value by value) - stepping two-at-a-time misaligns every pair after
// the first sentinel and draws garbage streaks (the bug this replaces). Segments that
// jump the antimeridian (|dlon| >= 180) are skipped so no line crosses the whole map.
template <typename F>
static void walk_coast(int x0, int y0, int mw, int mh, F &&f)
{
    const int vals = (int)(sizeof(WORLD_MAP) / sizeof(WORLD_MAP[0]));
    int i = 0, px = 0, py = 0;
    float plon = 0;
    bool pen = false;
    while (i < vals) {
        int16_t v = WORLD_MAP[i++];
        if (v == 0x7FFF) { pen = false; continue; }
        if (i >= vals) break;
        float lon = v / 10.0f, lat = WORLD_MAP[i++] / 10.0f;
        int x = x0 + (int)((lon + 180.0f) / 360.0f * mw);
        int y = y0 + (int)((85.0f - lat) / 170.0f * mh);
        if (pen && fabsf(lon - plon) < 180.0f) f(px, py, x, y);
        px = x; py = y; plon = lon; pen = true;
    }
}

static void view_map(int top, int h, int y0)
{
    // Letterbox to the equirectangular 2:1 aspect instead of stretching to the panel.
    int mw = W - 8;
    int mh_avail = (top + h - 4) - y0 - 2;
    int mh = mw / 2;                       // 360x170 deg at 2:1 ~ panel aspect
    if (mh > mh_avail) mh = mh_avail;
    int x0 = 4, my0 = y0 + 1 + (mh_avail - mh) / 2;

    d.fillRect(x0, my0, mw, mh, MAP_OCEAN);
    // graticule every 30 degrees
    for (int lon = -150; lon <= 150; lon += 30) {
        int x = x0 + (lon + 180) * mw / 360;
        d.drawLine(x, my0, x, my0 + mh, MAP_GRAT);
    }
    for (int lat = -60; lat <= 60; lat += 30) {
        int y = my0 + (85 - lat) * mh / 170;
        d.drawLine(x0, y, x0 + mw, y, MAP_GRAT);
    }

    // Land fill: even-odd scanline rule across all rings (handles islands and lakes).
    for (int yy = my0; yy < my0 + mh; yy++) {
        int xs[160]; int nx = 0;
        walk_coast(x0, my0, mw, mh, [&](int x1, int y1, int x2, int y2) {
            if ((y1 <= yy && y2 > yy) || (y2 <= yy && y1 > yy)) {
                if (nx < 160) xs[nx++] = x1 + (yy - y1) * (x2 - x1) / (y2 - y1);
            }
        });
        for (int a = 1; a < nx; a++) {          // insertion sort (nx is small per row)
            int v = xs[a], b = a - 1;
            while (b >= 0 && xs[b] > v) { xs[b + 1] = xs[b]; b--; }
            xs[b + 1] = v;
        }
        for (int k = 0; k + 1 < nx; k += 2)
            if (xs[k + 1] > xs[k]) d.fillRect(xs[k], yy, xs[k + 1] - xs[k] + 1, 1, MAP_LAND);
    }
    // Coastline outline on top of the fill.
    walk_coast(x0, my0, mw, mh, [&](int x1, int y1, int x2, int y2) {
        d.drawLine(x1, y1, x2, y2, MAP_COAST);
    });

    nucleo_gps_state_t st;
    bool seen = nucleo_gps_get(&st);
    if (seen && st.fix) {
        int x = x0 + (int)((st.lon_deg + 180.0) / 360.0 * mw);
        int y = my0 + (int)((85.0 - st.lat_deg) / 170.0 * mh);
        d.drawCircle(x, y, 5, 0xFFFF);
        d.fillCircle(x, y, 2, C_RED);
        d.drawLine(x - 8, y, x - 2, y, C_RED); d.drawLine(x + 2, y, x + 8, y, C_RED);
        d.drawLine(x, y - 8, x, y - 2, C_RED); d.drawLine(x, y + 2, x, y + 8, C_RED);
    }
    d.setTextSize(1); d.setTextColor(FG, MAP_OCEAN);
    char b[64];
    if (!seen) {
        snprintf(b, sizeof(b), "%s", TR5("Nessun segnale GNSS - modulo assente o senza cielo", "No GNSS signal - module absent or no sky view",
                                         "Sin señal GNSS: módulo ausente o sin vista del cielo", "Pas de signal GNSS", "Kein GNSS-Signal"));
        d.setCursor(8, my0 + mh / 2); d.print(b);
    } else if (st.fix) {
        char la[28], lo[28];
        fmt_coord(st.lat_deg, true, la, sizeof(la)); fmt_coord(st.lon_deg, false, lo, sizeof(lo));
        snprintf(b, sizeof(b), "%s  %s  alt %.0f m", la, lo, (double)st.alt_m);
        d.setCursor(8, my0 + 2); d.print(b);
    } else {
        snprintf(b, sizeof(b), "%s (%d sats)", TR5("In attesa del fix...", "Waiting for a fix...", "Esperando el fix...", "En attente du fix", "Warte auf Fix"),
                 st.sats_view);
        d.setCursor(8, my0 + mh / 2); d.print(b);
    }
}

static void view_sky(int top, int h, int y0)
{
    int cx = W / 2, cy = y0 + (top + h - y0) / 2;
    int R = (top + h - y0) / 2 - 6; if (R > 52) R = 52;
    d.drawCircle(cx, cy, R, MUTED);
    d.drawCircle(cx, cy, R * 2 / 3, dim_color(MUTED, 60));
    d.drawCircle(cx, cy, R / 3, dim_color(MUTED, 60));
    d.drawLine(cx - R, cy, cx + R, cy, dim_color(MUTED, 45));
    d.drawLine(cx, cy - R, cx, cy + R, dim_color(MUTED, 45));
    d.setTextSize(1); d.setTextColor(MUTED, BG);
    d.setCursor(cx - 2, cy - R - 8); d.print("N");
    d.setCursor(cx + R + 2, cy - 3); d.print("E");
    d.setCursor(cx - 2, cy + R + 1); d.print("S");
    d.setCursor(cx - R - 8, cy - 3); d.print("W");
    nucleo_gps_sat_t sats[48];
    int ns = nucleo_gps_sats(sats, 48);
    for (int i = 0; i < ns; i++) {
        float az = sats[i].azim * 0.0174533f, el = sats[i].elev * 0.0174533f;
        float r = R * (1.5708f - el) / 1.5708f;
        int x = cx + (int)(r * sinf(az)), y = cy - (int)(r * cosf(az));
        unsigned short c = sys_color(sats[i].sys);
        int rad = 2 + sats[i].snr / 18; if (rad > 4) rad = 4;
        if (sats[i].used) d.fillCircle(x, y, rad + 1, c);
        else d.drawCircle(x, y, rad, dim_color(c, 60));
    }
    char b[48];
    nucleo_gps_state_t st; nucleo_gps_get(&st);
    snprintf(b, sizeof(b), "GP GL GA BD GQ: %d used %d", ns, st.sats_used);
    d.setCursor(8, y0 + 2); d.print(b);
}

static void kv(int x, int y, const char *k, const char *v)
{
    d.setTextSize(1); d.setTextColor(MUTED, BG); d.setCursor(x, y); d.print(k);
    d.setTextColor(FG, BG); d.setCursor(x + 62, y); d.print(v);
}
static void view_data(int top, int h, int y0)
{
    (void)top; (void)h;
    nucleo_gps_state_t st;
    char b[64], v[40];
    if (!nucleo_gps_get(&st)) {
        kv(8, y0 + 4, "GNSS", TR5("assente", "absent", "ausente", "absent", "fehlt"));
        kv(8, y0 + 18, "hint", "Cap LoRa-1262?");
        return;
    }
    fmt_coord(st.lat_deg, true, v, sizeof(v));  kv(8, y0 + 4, "LAT", v);
    fmt_coord(st.lon_deg, false, v, sizeof(v)); kv(8, y0 + 18, "LON", v);
    snprintf(b, sizeof(b), "%.1f m", (double)st.alt_m); kv(8, y0 + 32, "ALT", b);
    snprintf(b, sizeof(b), "%.1f km/h %.0f\xc2\xb0", (double)st.speed_kmh, (double)st.course_deg); kv(8, y0 + 46, "VEL", b);
    snprintf(b, sizeof(b), "%d / %d", st.sats_used, st.sats_view); kv(8, y0 + 60, "SATS", b);
    snprintf(b, sizeof(b), "%.1f / %.1f / %.1f", (double)st.hdop, (double)st.pdop, (double)st.vdop); kv(8, y0 + 74, "HDOP..", b);
    snprintf(b, sizeof(b), "Q%d %lu frasi", st.fix_quality, (unsigned long)st.sentences); kv(8, y0 + 88, "FIX", b);
    snprintf(b, sizeof(b), "%02d:%02d:%02d UTC", st.hour, st.min, st.sec); kv(8, y0 + 102, "UTC", b);
}

static void view_lora(int top, int h, int y0)
{
    (void)top; (void)h;
    d.setTextSize(1);
    char b[72];
    if (!nucleo_lora_present()) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 4);
        d.print(TR5("SX1262 non rilevato - Cap LoRa-1262 montata?", "SX1262 not detected - is the Cap LoRa-1262 fitted?",
                    "SX1262 no detectado: ¿está montada la Cap LoRa-1262?", "SX1262 non detecte", "SX1262 nicht erkannt"));
        return;
    }
    nucleo_lora_cfg_t cfg; nucleo_lora_cfg_get(&cfg);
    snprintf(b, sizeof(b), "%.1f MHz  SF%d BW%d CR4/%d", (double)cfg.freq_mhz, cfg.sf, cfg.bw_khz, cfg.cr);
    d.setTextColor(FG, BG); d.setCursor(8, y0 + 4); d.print(b);
    snprintf(b, sizeof(b), "+%d dBm  sync 0x%02x  TX %lu  RX %lu", cfg.power_dbm, cfg.sync_word,
             (unsigned long)nucleo_lora_tx_count(), (unsigned long)nucleo_lora_rx_count());
    d.setCursor(8, y0 + 18); d.print(b);
    if (s_lora_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(8, y0 + 34); d.print(s_lora_status); }
    if (s_lora_last[0]) {
        d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 50);
        d.print(TR5("Ultimo RX:", "Last RX:", "Último RX:", "Dernier RX:", "Letzter RX:"));
        d.setTextColor(FG, BG); d.setCursor(8, y0 + 62); d.print(s_lora_last);
    }
    d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 86);
    d.print(TR5("INVIO = invia pacchetto posizione", "ENTER = send position packet", "INTRO = enviar paquete de posición",
                "ENTREE = envoi position", "ENTER = Positionspaket senden"));
}

static void draw(void)
{
    int top = nucleo_app_content_top(), h = nucleo_app_content_height();
    d.fillRect(0, top, W, h, BG);
    char rt[40];
    nucleo_gps_state_t st; bool seen = nucleo_gps_get(&st);
    snprintf(rt, sizeof(rt), "%s %s", view_name(s_view),
             !seen ? "NO GNSS" : st.fix ? "FIX" : "...");
    int y0 = app_ui_title(TR5("GPS e LoRa", "GPS & LoRa", "GPS y LoRa", "GPS et LoRa", "GPS und LoRa"),
                          nucleo_lora_present() || seen ? C_GREEN : C_YELLOW, rt);
    switch (s_view) {
        case V_MAP:  view_map(top, h, y0);  break;
        case V_SKY:  view_sky(top, h, y0);  break;
        case V_DATA: view_data(top, h, y0); break;
        default:     view_lora(top, h, y0); break;
    }
}

// ---- input --------------------------------------------------------------------------------------
static void cycle(int dir)
{
    s_view = (s_view + dir + V_COUNT) % V_COUNT;
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void tab(void) { cycle(+1); }
static bool back(int key)
{
    if (key == NK_LEFT) { cycle(-1); return true; }
    return false;
}
static void send_test(void)
{
    if (!nucleo_lora_present()) {
        snprintf(s_lora_status, sizeof(s_lora_status), "%s", "SX1262 absent");
        nucleo_app_request_draw(); return;
    }
    nucleo_gps_state_t st;
    char pkt[96];
    if (nucleo_gps_get(&st) && st.fix)
        snprintf(pkt, sizeof(pkt), "NUCLEOOS GPS %.7f,%.7f alt%.0fm sats%d", st.lat_deg, st.lon_deg,
                 (double)st.alt_m, st.sats_used);
    else
        snprintf(pkt, sizeof(pkt), "NUCLEOOS GPS no-fix sats%d", st.sats_view);
    esp_err_t e = nucleo_lora_send((const uint8_t *)pkt, strlen(pkt));
    snprintf(s_lora_status, sizeof(s_lora_status), "%s (%d B)", e == ESP_OK ? "TX OK" : "TX FAIL", (int)strlen(pkt));
    nucleo_app_request_draw();
}
static void on_key(int key, char ch)
{
    if (key == NK_RIGHT) { cycle(+1); return; }
    if (s_view == V_LORA && key == NK_ENTER) { send_test(); return; }
    switch (ch) {
        case 'm': case 'M': s_view = V_MAP; break;
        case 's': case 'S': s_view = V_SKY; break;
        case 'd': case 'D': s_view = V_DATA; break;
        case 'l': case 'L': s_view = V_LORA; break;
        default: return;
    }
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void enter(void)
{
    s_view = V_MAP;
    s_last_draw_us = 0;
    nucleo_gps_init();   // idempotent: starts the UART task if the boot skipped it (e.g. solo)
    nucleo_lora_init(NULL, nucleo_kbd_i2c_bus());   // idempotent; enables the PI4IOE RF switch
    nucleo_app_set_hint(TR5("tab vista  \xe2\x86\x92 mappa  intro invia (LoRa)  esc esci",
                            "tab view   \xe2\x86\x92 map   enter send (LoRa)  esc back",
                            "tab vista  \xe2\x86\x92 mapa  intro envía (LoRa)  esc salir",
                            "tab vue    \xe2\x86\x92 carte enter envoi (LoRa)  esc retour",
                            "tab Ansicht \xe2\x86\x92 Karte enter senden (LoRa)  esc zurueck"));
    nucleo_app_set_tab_handler(tab);
    nucleo_app_set_back_handler(back);
    nucleo_app_set_poll_handler(poll);
    nucleo_app_request_draw();
}
static void on_exit(void) { s_lora_status[0] = 0; }

extern "C" void nucleo_register_gps(void)
{
    static const nucleo_app_def_t app = {
        "gps", "GPS e LoRa", "Tools", "Mappa mondo + satelliti GNSS e radio LoRa SX1262 (Cap LoRa-1262)",
        'G', C_GREEN, enter, on_key, nullptr, draw, on_exit, 0,
        nullptr, nullptr
    };
    nucleo_app_register(&app);
}
