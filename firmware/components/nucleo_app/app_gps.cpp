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
#include "nucleo_prefs.h"   // cap.* persistence from the LoRa config page
#include "nucleo_kbd.h"    // ADV system I2C bus (PI4IOE RF-switch enable)
#include "esp_timer.h"
#include "esp_log.h"   // globe redraw timing (WARN, throttled)
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_gfx.h"
#include "worldmap_data.h"
#include "borders_data.h"   // country borders (open polylines), drawn at zoom >= x4

enum { V_MAP, V_GLOBE, V_SKY, V_DATA, V_LORA, V_COUNT };
static int s_view;
// Map zoom: ENTER (or RIGHT) zooms in, centred on the GPS fix; backspace (or LEFT)
// zooms out; past the maximum the next ENTER wraps back to the whole world.
static const float ZSPAN[] = { 360.0f, 180.0f, 90.0f, 45.0f, 22.5f, 11.25f, 5.625f, 2.8125f, 1.40625f, 0.703125f };
#define ZMAX ((int)(sizeof(ZSPAN) / sizeof(ZSPAN[0])) - 1)
static int s_zoom;
// Globe view: auto-rotation offset (deg) added over the fix longitude; ENTER toggles
// auto-rotate, LEFT/RIGHT rotate manually, backspace recentres on the fix.
static float s_globe_rot;
static uint32_t s_globe_selkey;   // selected satellite (sys+prn), 0 = none
static int s_hint_view = -1;
static int s_drawn_view = -1;      // last view draw() painted (globe same-view frames skip the clear)
static uint32_t s_globe_panel_hash;   // panel/legend content hash: unchanged panel is not repainted
static bool s_globe_auto = true;
static int64_t s_last_rot_us;
static void globe_center(float *clon, float *clat)
{
    nucleo_gps_state_t st;
    bool seen = nucleo_gps_get(&st);
    if (seen && st.fix) { *clat = (float)st.lat_deg; *clon = (float)st.lon_deg + s_globe_rot; }
    else { *clat = 15.0f; *clon = s_globe_rot; }
    while (*clon > 180.0f) *clon -= 360.0f;
    while (*clon < -180.0f) *clon += 360.0f;
}
static int64_t s_last_draw_us;
static char s_lora_status[48] = "";
static char s_lora_last[64] = "";
enum { LP_LINK, LP_COMPOSE, LP_CONFIG };
static int s_lora_page;
static char s_compose[49] = "";
static int s_cfg_row;
static nucleo_lora_cfg_t s_cfg_edit;
static int s_beacon_s;                 // 0 = off, else interval seconds
static int64_t s_beacon_next_us;
static uint32_t s_beacon_count;
struct LoraLog { char text[36]; int rssi; int snr; uint32_t t_s; };
static LoraLog s_rxlog[4];
static int s_rxlog_n;
static int s_rssi_hist[24];
static int s_rssi_n;
static void send_test(void);   // fwd: the poll beacon sends through it

static const char *view_name(int i)
{
    switch (i) {
        case V_MAP:  return TR5("Mappa", "Map", "Mapa", "Carte", "Karte");
        case V_GLOBE: return TR5("Globo", "Globe", "Globo", "Globe", "Globus");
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

// Visible-change key: the poll checks state at 2 Hz but only requests a redraw when
// something the screen actually shows has changed. Without this the app repainted
// the whole map every 500 ms - and in direct-draw mode (no canvas after a tight
// boot) every repaint visibly blinks because the fill paints progressively.
// Each field is quantised to the precision its view displays, so standstill GPS
// jitter (alt +-0.1 m, SNR noise) does not trigger repaints either.
static uint32_t s_last_key;
static bool s_key_set;
static uint32_t state_key(void)
{
    uint32_t h = 2166136261u;
    auto mix = [&](uint32_t v) { h ^= v * 16777619u; };
    mix((uint32_t)s_view);
    nucleo_gps_state_t st;
    bool seen = nucleo_gps_get(&st);
    mix(seen ? 1u : 0u); mix(st.fix ? 1u : 0u);
    switch (s_view) {
        case V_MAP:
            mix((uint32_t)s_zoom); mix((uint32_t)st.sats_view);
            if (st.fix) {   // 0.01' units = the precision fmt_coord prints
                mix((uint32_t)llround(st.lat_deg * 5400.0));
                mix((uint32_t)llround(st.lon_deg * 5400.0));
                mix((uint32_t)llround(st.alt_m));
            }
            break;
        case V_GLOBE: {
            float clon, clat; globe_center(&clon, &clat);
            mix((uint32_t)llround(clon * 2.0f)); mix((uint32_t)llround(clat));   // 0.5deg buckets: up to 5 synced repaints/s while AUTO
            mix(s_globe_auto ? 1u : 0u);
            mix((uint32_t)st.sats_view); mix((uint32_t)st.sats_used);
            mix(s_globe_selkey);
            nucleo_gps_sat_t gsats[48];
            int gns = nucleo_gps_sats(gsats, 48);
            mix((uint32_t)gns);
            for (int i = 0; i < gns; i++) {   // 4deg buckets: satellite drift alone rarely repaints a paused globe
                mix(gsats[i].prn); mix((uint32_t)(gsats[i].elev / 4));
                mix((uint32_t)(gsats[i].azim / 4)); mix(gsats[i].used ? 1u : 0u);
            }
            break;
        }
        case V_SKY: {
            nucleo_gps_sat_t sats[48];
            int ns = nucleo_gps_sats(sats, 48);
            mix((uint32_t)ns); mix((uint32_t)st.sats_used);
            for (int i = 0; i < ns; i++) {   // SNR excluded: it jitters every second
                mix(sats[i].prn); mix((uint32_t)(sats[i].elev + 256));
                mix((uint32_t)sats[i].azim); mix(sats[i].sys[0]); mix(sats[i].sys[1]);
                mix(sats[i].used ? 1u : 0u);
            }
            break;
        }
        case V_DATA:
            mix((uint32_t)llround(st.lat_deg * 5400.0));
            mix((uint32_t)llround(st.lon_deg * 5400.0));
            mix((uint32_t)llround(st.alt_m));
            mix((uint32_t)llround(st.speed_kmh));
            mix((uint32_t)st.sats_used); mix((uint32_t)st.sats_view);
            mix((uint32_t)(st.hdop * 2.0f));
            mix((uint32_t)(st.hour * 3600 + st.min * 60 + st.sec / 5));   // clock in 5 s buckets
            break;
        default:   // V_LORA
            mix(nucleo_lora_tx_count()); mix(nucleo_lora_rx_count());
            mix((uint32_t)s_lora_page); mix((uint32_t)s_cfg_row);
            mix((uint32_t)s_beacon_s); mix(s_beacon_count);
            if (s_beacon_s > 0) {
                int64_t rem = (s_beacon_next_us - esp_timer_get_time()) / 2000000;
                mix((uint32_t)(rem > 0 ? rem : 0));
            }
            mix((uint32_t)s_rxlog_n);
            if (s_rxlog_n) mix((uint32_t)(s_rxlog[0].rssi + 200));
            mix((uint32_t)(s_cfg_edit.freq_mhz * 10.0f + 0.5f));
            mix((uint32_t)s_cfg_edit.sf); mix((uint32_t)s_cfg_edit.bw_khz);
            mix((uint32_t)s_cfg_edit.cr); mix((uint32_t)(s_cfg_edit.power_dbm + 32));
            mix((uint32_t)s_cfg_edit.sync_word);
            for (const char *s = s_lora_last; *s; s++) mix((uint8_t)*s);
            for (const char *s = s_lora_status; *s; s++) mix((uint8_t)*s);
            for (const char *s = s_compose; *s; s++) mix((uint8_t)*s);
            break;
    }
    return h;
}

static bool poll(void)
{
    {   // globe auto-rotation advances with wall time, only while the view is up
        int64_t now = esp_timer_get_time();
        if (s_last_rot_us && s_view == V_GLOBE && s_globe_auto) {
            float dt = (float)(now - s_last_rot_us) / 1.0e6f;
            if (dt > 0.5f) dt = 0.5f;
            s_globe_rot += dt * 2.0f;                 // 2 deg/s: full spin in 3 minutes (readable)
            if (s_globe_rot >= 360.0f) s_globe_rot -= 360.0f;
        }
        s_last_rot_us = now;
    }
    // LoRa view: beacon transmissions when due + short receive windows (packet log live).
    if (s_view == V_LORA && nucleo_lora_present()) {
        int64_t now_us = esp_timer_get_time();
        if (s_beacon_s > 0 && now_us >= s_beacon_next_us) {
            send_test();   // position packet with status line
            s_beacon_count++;
            s_beacon_next_us = now_us + (int64_t)s_beacon_s * 1000000;
        }
        uint8_t buf[255]; size_t n = 0; int rssi = 0, snr = 0;
        if (nucleo_lora_recv(buf, sizeof(buf), 90, &n, &rssi, &snr) == ESP_OK) {
            int o = snprintf(s_lora_last, sizeof(s_lora_last), "%d dBm SNR %.1f: ", rssi, snr / 10.0);
            for (size_t i = 0; i < n && o < (int)sizeof(s_lora_last) - 1; i++)
                s_lora_last[o++] = (buf[i] >= 32 && buf[i] < 127) ? (char)buf[i] : '.';
            s_lora_last[o] = 0;
            for (int i = 3; i > 0; i--) s_rxlog[i] = s_rxlog[i - 1];   // newest first
            LoraLog &e = s_rxlog[0];
            memset(&e, 0, sizeof(e));
            e.rssi = rssi; e.snr = snr; e.t_s = (uint32_t)(esp_timer_get_time() / 1000000);
            for (size_t i = 0; i < n && i < sizeof(e.text) - 1; i++)
                e.text[i] = (buf[i] >= 32 && buf[i] < 127) ? (char)buf[i] : '.';
            if (s_rxlog_n < 4) s_rxlog_n++;
            if (s_rssi_n < 24) s_rssi_hist[s_rssi_n++] = rssi;
            else { memmove(&s_rssi_hist[0], &s_rssi_hist[1], 23 * sizeof(int)); s_rssi_hist[23] = rssi; }
            s_last_draw_us = 0;
            s_key_set = false;   // new packet: draw() re-syncs the key when it paints
            return true;
        }
    }
    {   // AUTO globe spin refreshes at 5 fps (synced steps); everything else checks at 2 Hz
        int fps = (s_view == V_GLOBE && s_globe_auto) ? 5 : 2;
        if (!app_ui_frame_due(&s_last_draw_us, fps)) return false;
    }
    uint32_t k = state_key();
    if (s_key_set && k == s_last_key) return false;            // nothing visible changed: no repaint, no blink
    s_last_key = k; s_key_set = true;
    return true;
}

// ---- views --------------------------------------------------------------------------------------
// World map palette (RGB565 literals): deep ocean, steel-blue land, pale coastline.
#define MAP_OCEAN   0x0866   // ~(8,26,48)
#define MAP_LAND    0x3170   // ~(55,92,128)
#define MAP_COAST   0xB37E   // ~(180,215,245)
#define MAP_GRAT    0x10A8   // ~(18,44,70)
#define MAP_BORDER  0xCAAC   // ~(200,170,100) amber

// Per-row scanline crossings collected in ONE walk of the coast table (the table is
// lon/lat PAIRS separated by 0x7FFF sentinels and must be consumed SEQUENTIALLY -
// stepping two-at-a-time misaligns every pair after a sentinel). The world row
// through Indonesia peaks at 56 crossings, so the cap is 72: dropping crossings
// would break the even-odd pairing (streaks/bands) on those rows.
#define MAP_MAXROWS 120
#define MAP_MAXCROSS 72
static int16_t s_cross[MAP_MAXROWS][MAP_MAXCROSS];
static uint8_t s_cross_n[MAP_MAXROWS];
static uint16_t s_glb[96 * 96];   // globe disc offscreen (one pushImage burst, no progressive blink)

// Walk every segment of a deg x10 pair table once under the current view window
// (centre cenlon/cenlat, degpp degrees per pixel, pixel centre ccx/ccy), invoking
// f(x1,y1,x2,y2) per segment. Three correctness rules, all learned the hard way:
//  - close_ring: land rings are OPEN in the table (last point != first); without the
//    closing segment the fill's even-odd parity breaks on the gap's rows (streaks).
//  - relative wrap: a segment straddling the cenlon+-180 discontinuity flips its
//    endpoints to opposite screen edges (a 900px line across the map) - skip it
//    when the wrapped delta jumps by >=180 (raw |dlon|>=180 is the same guard for
//    segments stored across the data antimeridian).
//  - pixel dedup: at world zoom most table points share a pixel; emitting them all
//    aliases the outline into noise. Zero-length pixel segments are skipped.
template <typename F>
static void walk_coast(const int16_t *tab, int vals, bool close_ring,
                       float cenlon, float cenlat, float degpp, int ccx, int ccy, F &&f)
{
    int i = 0, px = 0, py = 0, sx = 0, sy = 0;
    float plon = 0, pdl = 0, slon = 0, sdl = 0;
    bool pen = false;
    auto seg = [&](int x, int y, float lon, float dl) {
        if (fabsf(lon - plon) < 180.0f && fabsf(dl - pdl) < 180.0f && (x != px || y != py))
            f(px, py, x, y);
    };
    while (i < vals) {
        int16_t v = tab[i++];
        if (v == 0x7FFF) {
            if (pen && close_ring) seg(sx, sy, slon, sdl);   // land rings: close the loop
            pen = false;
            continue;
        }
        if (i >= vals) break;
        float lon = v / 10.0f, lat = tab[i++] / 10.0f;
        float dl = lon - cenlon;
        while (dl > 180.0f) dl -= 360.0f;
        while (dl < -180.0f) dl += 360.0f;
        int x = ccx + (int)(dl / degpp);
        int y = ccy - (int)((lat - cenlat) / degpp);
        if (!pen) { sx = x; sy = y; slon = lon; sdl = dl; pen = true; }
        else seg(x, y, lon, dl);
        px = x; py = y; plon = lon; pdl = dl;
    }
}

static void view_map(int top, int h, int y0)
{
    nucleo_gps_state_t st;
    bool seen = nucleo_gps_get(&st);
    float span = ZSPAN[s_zoom];
    float cenlon = (seen && st.fix) ? (float)st.lon_deg : 0.0f;   // focus: your position
    float cenlat = (seen && st.fix) ? (float)st.lat_deg : 0.0f;

    // Fit the FULL +-85 deg data band: width follows from the available height at the
    // uniform deg/px scale. (The old mw=W-8 letterbox showed only +-69 deg at world
    // zoom - Antarctica was cut off at the bottom edge, hence the visible "cut".)
    int mh_avail = (top + h - 4) - y0 - 2;
    int mw = (int)(mh_avail * 360.0f / 170.0f);
    if (mw > W - 8) mw = W - 8;
    int mh = mh_avail;
    if (mh > MAP_MAXROWS) mh = MAP_MAXROWS;
    int x0 = (W - mw) / 2, my0 = y0 + 1 + (mh_avail - mh) / 2;
    float degpp = span / mw;               // degrees per pixel (same on both axes)
    float lat_half = degpp * mh / 2.0f;
    if (lat_half < 85.0f) {                // keep the window inside the data band
        if (cenlat > 85.0f - lat_half) cenlat = 85.0f - lat_half;
        if (cenlat < -85.0f + lat_half) cenlat = -85.0f + lat_half;
    } else cenlat = 0.0f;
    int ccx = x0 + mw / 2, ccy = my0 + mh / 2;

    d.fillRect(x0, my0, mw, mh, MAP_OCEAN);

    // graticule: largest step that still spaces lines >= ~26 px apart (30 deg at world zoom)
    {
        static const float GSTEPS[] = { 30, 10, 5, 2, 1, 0.5f, 0.25f, 0.1f, 0.05f };
        float step = 30.0f;   // finest step whose lines still space >= ~26 px apart
        for (size_t gi = 0; gi < sizeof(GSTEPS) / sizeof(GSTEPS[0]); gi++)
            if (GSTEPS[gi] / degpp >= 26.0f) step = GSTEPS[gi];
        float lo = cenlon - span / 2, hi = cenlon + span / 2;
        float g = ceilf(lo / step) * step;
        for (; g <= hi; g += step) {
            float dl = g - cenlon; while (dl > 180.0f) dl -= 360.0f; while (dl < -180.0f) dl += 360.0f;
            int x = ccx + (int)(dl / degpp);
            if (x >= x0 && x < x0 + mw) d.drawLine(x, my0, x, my0 + mh, MAP_GRAT);
        }
        float la0 = cenlat - lat_half, la1 = cenlat + lat_half;
        g = ceilf(la0 / step) * step;
        for (; g <= la1; g += step) {
            int y = ccy - (int)((g - cenlat) / degpp);
            if (y >= my0 && y < my0 + mh) d.drawLine(x0, y, x0 + mw, y, MAP_GRAT);
        }
    }

    // Land fill: one walk collects each segment's crossings into its rows, then the
    // even-odd rule fills between pairs (islands and lakes come out right).
    memset(s_cross_n, 0, sizeof(s_cross_n));
    walk_coast(WORLD_MAP, (int)(sizeof(WORLD_MAP) / sizeof(WORLD_MAP[0])), true, cenlon, cenlat, degpp, ccx, ccy,
               [&](int x1, int y1, int x2, int y2) {
        int ya = y1 < y2 ? y1 : y2, yb = y1 < y2 ? y2 : y1;
        if (yb <= my0 || ya >= my0 + mh) return;
        if (ya < my0) ya = my0;
        if (yb > my0 + mh) yb = my0 + mh;
        for (int yy = ya; yy < yb; yy++) {
            int r = yy - my0;
            if (s_cross_n[r] < MAP_MAXCROSS)
                s_cross[r][s_cross_n[r]++] = (int16_t)(x1 + (yy - y1) * (x2 - x1) / (y2 - y1));
        }
    });
    for (int r = 0; r < mh; r++) {
        int16_t *xs = s_cross[r];
        int nx = s_cross_n[r];
        for (int a = 1; a < nx; a++) {
            int16_t v = xs[a]; int b = a - 1;
            while (b >= 0 && xs[b] > v) { xs[b + 1] = xs[b]; b--; }
            xs[b + 1] = v;
        }
        for (int k = 0; k + 1 < nx; k += 2) {
            int xa = xs[k] < x0 ? x0 : xs[k];
            int xb = xs[k + 1] > x0 + mw - 1 ? x0 + mw - 1 : xs[k + 1];
            if (xb > xa) d.fillRect(xa, my0 + r, xb - xa + 1, 1, MAP_LAND);
        }
    }
    // Liang-Barsky clip of a segment to the map rectangle: without it, coastline and
    // border segments crossing the frame spill past it onto the surrounding BG
    // (e.g. North America drawn above the frame at x4), which reads as a broken cut.
    auto clip_seg = [&](int &lx1, int &ly1, int &lx2, int &ly2) -> bool {
        float dx = (float)(lx2 - lx1), dy = (float)(ly2 - ly1), t0 = 0.0f, t1 = 1.0f;
        auto cl = [&](float pp, float qq) -> bool {
            if (pp == 0.0f) return qq >= 0.0f;
            float r = qq / pp;
            if (pp < 0.0f) { if (r > t1) return false; if (r > t0) t0 = r; }
            else           { if (r < t0) return false; if (r < t1) t1 = r; }
            return true;
        };
        if (!cl(-dx, (float)(lx1 - x0)) || !cl(dx, (float)(x0 + mw - 1 - lx1)) ||
            !cl(-dy, (float)(ly1 - my0)) || !cl(dy, (float)(my0 + mh - 1 - ly1))) return false;
        int nx1 = lx1 + (int)(dx * t0), ny1 = ly1 + (int)(dy * t0);
        int nx2 = lx1 + (int)(dx * t1), ny2 = ly1 + (int)(dy * t1);
        lx1 = nx1; ly1 = ny1; lx2 = nx2; ly2 = ny2;
        return true;
    };
    // Country borders (amber) under the coastline, from x4 in: at world zoom they
    // would only alias into noise, and the landmass shapes already read fine.
    if (span <= 90.0f) {
        walk_coast(BORDER_MAP, (int)(sizeof(BORDER_MAP) / sizeof(BORDER_MAP[0])), false, cenlon, cenlat, degpp, ccx, ccy,
                   [&](int x1, int y1, int x2, int y2) {
            if (x1 < x0 - 40 || x1 > x0 + mw + 40 || x2 < x0 - 40 || x2 > x0 + mw + 40) return;
            if (y1 < my0 - 40 || y1 > my0 + mh + 40 || y2 < my0 - 40 || y2 > my0 + mh + 40) return;
            if (clip_seg(x1, y1, x2, y2)) d.drawLine(x1, y1, x2, y2, MAP_BORDER);
        });
    }
    // Coastline outline on top of the fill.
    walk_coast(WORLD_MAP, (int)(sizeof(WORLD_MAP) / sizeof(WORLD_MAP[0])), true, cenlon, cenlat, degpp, ccx, ccy,
               [&](int x1, int y1, int x2, int y2) {
        if (x1 < x0 - 40 || x1 > x0 + mw + 40 || x2 < x0 - 40 || x2 > x0 + mw + 40) return;
        if (y1 < my0 - 40 || y1 > my0 + mh + 40 || y2 < my0 - 40 || y2 > my0 + mh + 40) return;
        if (clip_seg(x1, y1, x2, y2)) d.drawLine(x1, y1, x2, y2, MAP_COAST);
    });
    d.drawRect(x0, my0, mw, mh, dim_color(MAP_COAST, 45));   // frame: the map ends cleanly here

    if (seen && st.fix) {
        float dl = (float)st.lon_deg - cenlon;
        while (dl > 180.0f) dl -= 360.0f;
        while (dl < -180.0f) dl += 360.0f;
        int x = ccx + (int)(dl / degpp);                    // == ccx unless lat clamp shifted the centre
        int y = ccy - (int)(((float)st.lat_deg - cenlat) / degpp);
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
        d.setCursor(8, my0 + mh / (s_zoom ? 1 : 2) ); d.print(b);
    } else if (st.fix) {
        char la[28], lo[28];
        fmt_coord(st.lat_deg, true, la, sizeof(la)); fmt_coord(st.lon_deg, false, lo, sizeof(lo));
        snprintf(b, sizeof(b), "%s %s %.0fm", la, lo, (double)st.alt_m);
        d.setCursor(8, my0 + 2); d.print(b);
    } else {
        snprintf(b, sizeof(b), "%s (%d sats)", TR5("In attesa del fix...", "Waiting for a fix...", "Esperando el fix...", "En attente du fix", "Warte auf Fix"),
                 st.sats_view);
        d.setCursor(8, my0 + mh / 2); d.print(b);
    }
    // zoom factor + ground scale, top-right
    {
        float camp = cosf(cenlat * 0.0174533f);
        float kmpx = degpp * 111.32f * (camp > 0.05f ? camp : 0.05f);
        char zb[40];
        if (kmpx >= 1.0f) snprintf(zb, sizeof(zb), "x%d %.1fkm/px", (int)(360.0f / span + 0.5f), (double)kmpx);
        else snprintf(zb, sizeof(zb), "x%d %dm/px", (int)(360.0f / span + 0.5f), (int)(kmpx * 1000.0f + 0.5f));
        int tw = (int)strlen(zb) * 6;
        d.setCursor(x0 + mw - tw - 2, my0 + 2); d.print(zb);
    }
}

// ---- globe view -----------------------------------------------------------------------------------
// Orthographic Earth: the coast/border tables projected on a sphere centred on
// globe_center() (your fix, auto-rotating). Segments are clipped to the visible
// hemisphere by bisecting in lon/lat where they cross the limb. Satellites are
// placed where they appear from your position: the point at angular distance
// (90-elev) from you along their azimuth - zenith satellites sit over you,
// horizon ones near the limb. ENTER toggles auto-rotation, LEFT/RIGHT spin by
// hand, backspace recentres on your fix.
struct GlobeProj {
    float clon, clat, s1, c1;   // centre lon/lat (deg) + sin/cos of centre lat
    int R, cx, cy;
    GlobeProj(float clon_, float clat_, int R_, int cx_, int cy_)
        : clon(clon_), clat(clat_), R(R_), cx(cx_), cy(cy_)
    {
        float r = clat * 0.0174533f;
        s1 = sinf(r); c1 = cosf(r);
    }
    static float wrap180(float deg)   // NB: not 'd' - app_gfx.h macros d to the display
    {
        while (deg > 180.0f) deg -= 360.0f;
        while (deg < -180.0f) deg += 360.0f;
        return deg;
    }
    float cosc_at(float dl_deg, float lat_deg) const
    {
        float sp, cp, sd, cd;
        sincosf(lat_deg * 0.0174533f, &sp, &cp);
        sincosf(dl_deg * 0.0174533f, &sd, &cd);
        (void)sd;
        return s1 * sp + c1 * cp * cd;
    }
    // Project lon/lat; returns cosc (visible iff > 0). x/y written regardless.
    float project(float lon, float lat, int &x, int &y) const
    {
        float sp, cp, sd, cd;
        sincosf(lat * 0.0174533f, &sp, &cp);
        sincosf(wrap180(lon - clon) * 0.0174533f, &sd, &cd);
        float cosc = s1 * sp + c1 * cp * cd;
        x = cx + (int)(R * cp * sd);
        y = cy - (int)(R * (c1 * sp - s1 * cp * cd));
        return cosc;
    }
    // Limb-clipped pixel segment for a lon/lat pair; false when off-globe/degenerate.
    bool seg(float lon1, float lat1, float lon2, float lat2, int &x1, int &y1, int &x2, int &y2) const
    {
        float dl1 = wrap180(lon1 - clon), dl2 = wrap180(lon2 - clon);
        while (dl2 - dl1 > 180.0f) dl2 -= 360.0f;
        while (dl1 - dl2 > 180.0f) dl2 += 360.0f;
        float c1v = cosc_at(dl1, lat1), c2v = cosc_at(dl2, lat2);
        if (c1v <= 0.0f && c2v <= 0.0f) return false;
        auto point_at = [&](float tt, float &lon, float &lat) {
            lon = clon + dl1 + (dl2 - dl1) * tt;
            lat = lat1 + (lat2 - lat1) * tt;
        };
        if (c1v <= 0.0f || c2v <= 0.0f) {   // bisect to the limb crossing
            float lo = 0.0f, hi = 1.0f;
            for (int it = 0; it < 7; it++) {
                float mid = (lo + hi) / 2.0f, lon, lat;
                point_at(mid, lon, lat);
                float cc = cosc_at(dl1 + (dl2 - dl1) * mid, lat);
                if (c1v <= 0.0f) { if (cc <= 0.0f) lo = mid; else hi = mid; }
                else             { if (cc > 0.0f) lo = mid; else hi = mid; }
            }
            float lon, lat;
            if (c1v <= 0.0f) { point_at(hi, lon, lat); project(lon, lat, x1, y1); project(lon2, lat2, x2, y2); }
            else             { project(lon1, lat1, x1, y1); point_at(lo, lon, lat); project(lon, lat, x2, y2); }
        } else {
            project(lon1, lat1, x1, y1);
            project(lon2, lat2, x2, y2);
        }
        return x1 != x2 || y1 != y2;
    }
};

// Fast globe walk: each kept point is projected ONCE (the previous version called
// GlobeProj::seg per segment, recomputing trig for both endpoints every time -
// roughly 8 trig calls per segment). A cheap angular pre-filter also skips points
// closer than 1.5 deg to the last kept one: at R=42px (2.1 deg/px at disc centre)
// they project onto the same pixel anyway. Limb crossings still bisect in lon/lat.
template <typename F>
static void walk_globe(const int16_t *tab, int vals, bool close_ring, const GlobeProj &gp, F &&f)
{
    int i = 0;
    float plon = 0, plat = 0, flon = 0, flat = 0;
    int px = 0, py = 0, fx = 0, fy = 0;
    float pcosc = -1.0f, fcosc = -1.0f;
    bool pen = false;
    auto emit_to = [&](float lon, float lat, int x, int y, float cosc) {
        if (pcosc > 0.0f && cosc > 0.0f) {
            if (x != px || y != py) f(px, py, x, y);
        } else if (pcosc > 0.0f || cosc > 0.0f) {   // crosses the limb: bisect to the boundary
            float dl1 = GlobeProj::wrap180(plon - gp.clon), dl2 = GlobeProj::wrap180(lon - gp.clon);
            while (dl2 - dl1 > 180.0f) dl2 -= 360.0f;
            while (dl1 - dl2 > 180.0f) dl2 += 360.0f;
            float lo = 0.0f, hi = 1.0f;
            for (int it = 0; it < 7; it++) {
                float mid = (lo + hi) / 2.0f;
                float cc = gp.cosc_at(dl1 + (dl2 - dl1) * mid, plat + (lat - plat) * mid);
                if (pcosc > 0.0f) { if (cc > 0.0f) lo = mid; else hi = mid; }
                else              { if (cc <= 0.0f) lo = mid; else hi = mid; }
            }
            float tt = pcosc > 0.0f ? lo : hi;
            int bx2, by2;
            gp.project(gp.clon + dl1 + (dl2 - dl1) * tt, plat + (lat - plat) * tt, bx2, by2);
            if (pcosc > 0.0f) { if (bx2 != px || by2 != py) f(px, py, bx2, by2); }
            else if (x != bx2 || y != by2) f(bx2, by2, x, y);
        }
        plon = lon; plat = lat; px = x; py = y; pcosc = cosc;
    };
    auto consider = [&](float lon, float lat) {
        if (pen && fabsf(GlobeProj::wrap180(lon - plon)) < 2.2f && fabsf(lat - plat) < 2.2f)
            return;   // sub-pixel at this disc radius: skip the trig entirely
        int x, y;
        float cc = gp.project(lon, lat, x, y);
        if (!pen) {
            flon = lon; flat = lat; fx = x; fy = y; fcosc = cc;
            plon = lon; plat = lat; px = x; py = y; pcosc = cc;
            pen = true;
            return;
        }
        emit_to(lon, lat, x, y, cc);
    };
    while (i < vals) {
        int16_t v = tab[i++];
        if (v == 0x7FFF) {
            if (pen && close_ring) emit_to(flon, flat, fx, fy, fcosc);   // land rings close in the table walk
            pen = false;
            continue;
        }
        if (i >= vals) break;
        consider(v / 10.0f, tab[i++] / 10.0f);
    }
}

// Satellites sorted for the globe panel (highest elevation first, then SNR).
static int globe_sat_list(nucleo_gps_sat_t *out)
{
    int ns = nucleo_gps_sats(out, 48);
    for (int i = 0; i < ns; i++)
        for (int j = i + 1; j < ns; j++)
            if (out[j].elev > out[i].elev || (out[j].elev == out[i].elev && out[j].snr > out[i].snr)) {
                nucleo_gps_sat_t tmp = out[i]; out[i] = out[j]; out[j] = tmp;
            }
    return ns;
}
static uint32_t sat_key(const nucleo_gps_sat_t *s)
{
    return ((uint32_t)(uint8_t)s->sys[0] << 14) | ((uint32_t)(uint8_t)s->sys[1] << 7) | s->prn;
}
// Where a satellite appears from the observer: angular distance (90-elev) along azimuth.
static void sat_lonlat(const nucleo_gps_sat_t *s, float phi0, float lam0, float &lon, float &lat)
{
    float rho = (90.0f - s->elev) * 0.0174533f;
    float az = s->azim * 0.0174533f;
    float sr = sinf(rho), cr = cosf(rho);
    float sp0 = sinf(phi0), cp0 = cosf(phi0);
    lat = asinf(sp0 * cr + cp0 * sr * cosf(az)) / 0.0174533f;
    lon = (lam0 + atan2f(sr * sinf(az), cp0 * cr - sp0 * sr * cosf(az))) / 0.0174533f;
}

static void view_globe(int top, int h, int y0)
{
    int64_t t_start_us = esp_timer_get_time();
    nucleo_gps_state_t st;
    bool seen = nucleo_gps_get(&st);
    float clon, clat;
    globe_center(&clon, &clat);

    int mh_avail = (top + h - 4) - y0 - 2;
    int mw = (int)(mh_avail * 360.0f / 170.0f);
    if (mw > W - 8) mw = W - 8;
    int mh = mh_avail;
    int x0 = (W - mw) / 2, my0 = y0 + 1;
    int R = (mw < mh ? mw : mh) / 2 - 3;
    if (R < 10) R = 10;
    int cx = x0 + 68, cy = my0 + mh / 2;   // disc left-of-centre: room for the satellite panel
    GlobeProj gp(clon, clat, R, cx, cy);

    // The disc is rendered into a RAM buffer and blitted once with pushImage: in
    // direct-draw mode drawing thousands of segments straight to the panel paints
    // progressively and blinks badly at rotation speed; one burst does not.
    const int bx = cx - 48, by = cy - 48;   // buffer covers [bx,bx+96) x [by,by+96)
    auto put = [&](int x, int y, unsigned short col) {
        int lx = x - bx, ly = y - by;
        if (lx >= 0 && lx < 96 && ly >= 0 && ly < 96) s_glb[ly * 96 + lx] = col;
    };
    auto buf_line = [&](int x1, int y1, int x2, int y2, unsigned short col) {
        int dx = abs(x2 - x1), sx = x1 < x2 ? 1 : -1;
        int dy = -abs(y2 - y1), sy = y1 < y2 ? 1 : -1;
        int err = dx + dy;
        for (;;) {
            put(x1, y1, col);
            if (x1 == x2 && y1 == y2) break;
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x1 += sx; }
            if (e2 <= dx) { err += dx; y1 += sy; }
        }
    };
    auto buf_circle = [&](int x, int y, int r, unsigned short col) {
        int steps = r * 4 + 8;
        for (int i = 0; i < steps; i++) {
            float a = 6.2831853f * i / steps;
            put(x + (int)(r * cosf(a)), y + (int)(r * sinf(a)), col);
        }
    };
    auto buf_fillcirc = [&](int x, int y, int r, unsigned short col) {
        for (int dy = -r; dy <= r; dy++) {
            int hw = (int)sqrtf((float)(r * r - dy * dy));
            for (int dx = -hw; dx <= hw; dx++) put(x + dx, y + dy, col);
        }
    };
    for (int i = 0; i < 96 * 96; i++) s_glb[i] = BG;   // corners match the cleared screen
    for (int dy = -R; dy <= R; dy++) {   // ocean disc
        int hw = (int)sqrtf((float)(R * R - dy * dy));
        for (int dx = -hw; dx <= hw; dx++) put(cx + dx, cy + dy, MAP_OCEAN);
    }
    // graticule on the sphere: meridians/parallels every 30 deg, short steps near the limb
    for (int lon = -180; lon < 180; lon += 30)
        for (int lat = -80; lat < 80; lat += 5) {
            int x1, y1, x2, y2;
            if (gp.seg((float)lon, (float)lat, (float)lon, (float)lat + 5.0f, x1, y1, x2, y2))
                buf_line(x1, y1, x2, y2, MAP_GRAT);
        }
    for (int lat = -60; lat <= 60; lat += 30)
        for (int lon = -180; lon < 180; lon += 5) {
            int x1, y1, x2, y2;
            if (gp.seg((float)lon, (float)lat, (float)lon + 5.0f, (float)lat, x1, y1, x2, y2))
                buf_line(x1, y1, x2, y2, MAP_GRAT);
        }
    // borders, then coastline
    walk_globe(BORDER_MAP, (int)(sizeof(BORDER_MAP) / sizeof(BORDER_MAP[0])), false, gp,
               [&](int x1, int y1, int x2, int y2) { buf_line(x1, y1, x2, y2, MAP_BORDER); });
    walk_globe(WORLD_MAP, (int)(sizeof(WORLD_MAP) / sizeof(WORLD_MAP[0])), true, gp,
               [&](int x1, int y1, int x2, int y2) { buf_line(x1, y1, x2, y2, MAP_COAST); });

    nucleo_gps_sat_t sorted[48];
    int ns = 0;
    const nucleo_gps_sat_t *sel = nullptr;
    int sel_idx = -1;
    if (seen && st.fix) {
        float phi0 = (float)st.lat_deg * 0.0174533f, lam0 = (float)st.lon_deg * 0.0174533f;
        ns = globe_sat_list(sorted);
        // Panel/legend repaint only when their content hash changes (text repainted
        // every frame in direct-draw mode shimmers; an unchanged panel stays put).
        uint32_t ph = 2166136261u;
        auto pmix = [&](uint32_t v) { ph ^= v * 16777619u; };
        pmix((uint32_t)ns); pmix((uint32_t)st.sats_used); pmix(s_globe_selkey);
        pmix(s_globe_auto ? 1u : 0u);
        for (int i = 0; i < ns; i++) {
            pmix(sorted[i].prn); pmix((uint32_t)(sorted[i].elev + 256)); pmix(sorted[i].snr / 3);
            pmix((uint8_t)sorted[i].sys[0]); pmix((uint8_t)sorted[i].sys[1]); pmix(sorted[i].used ? 1u : 0u);
        }
        const bool do_panel = (ph != s_globe_panel_hash);
        if (do_panel) s_globe_panel_hash = ph;
        // constellation legend (left strip): colour chip + count per system present
        if (do_panel) {
            d.fillRect(x0, my0, 26, mh, BG);
            static const char *SYS5[5] = { "GP", "GL", "GA", "BD", "GQ" };
            int ly = my0 + 2;
            d.setTextSize(1); d.setTextColor(FG, BG); d.setCursor(x0 + 2, ly); d.print("SAT");
            ly += 11;
            for (int si = 0; si < 5; si++) {
                int cnt = 0;
                for (int i = 0; i < ns; i++) if (!strncmp(sorted[i].sys, SYS5[si], 2)) cnt++;
                if (!cnt) continue;
                char sb[8];
                d.fillRect(x0 + 2, ly + 1, 6, 6, sys_color(SYS5[si]));
                snprintf(sb, sizeof(sb), "%d", cnt);
                d.setTextColor(FG, BG); d.setCursor(x0 + 11, ly); d.print(sb);
                ly += 10;
            }
            char ub[8];
            snprintf(ub, sizeof(ub), "U%d", st.sats_used);
            d.setTextColor(FG, BG); d.setCursor(x0 + 2, ly); d.print(ub);
        }
        // dots for every satellite in view of the sky
        for (int i = 0; i < ns; i++) {
            float slon, slat;
            sat_lonlat(&sorted[i], phi0, lam0, slon, slat);
            int x, y;
            if (gp.project(slon, slat, x, y) <= 0.0f) continue;   // behind the planet
            unsigned short col = sys_color(sorted[i].sys);
            int rad = 1 + sorted[i].snr / 30; if (rad > 2) rad = 2;
            if (sorted[i].used) {
                buf_circle(x, y, rad + 1, 0xFFFF);
                buf_fillcirc(x, y, rad, col);
            } else buf_fillcirc(x, y, rad, dim_color(col, 55));
            if (sat_key(&sorted[i]) == s_globe_selkey) sel = &sorted[i], sel_idx = i;
        }
        if (sel) {
            float slon, slat;
            sat_lonlat(sel, phi0, lam0, slon, slat);
            // dashed great-circle arc observer -> selected satellite
            {
                float v1[3], v2[3];
                float p1 = phi0, l1 = lam0;
                v1[0] = cosf(p1) * cosf(l1); v1[1] = cosf(p1) * sinf(l1); v1[2] = sinf(p1);
                float p2 = slat * 0.0174533f, l2 = slon * 0.0174533f;
                v2[0] = cosf(p2) * cosf(l2); v2[1] = cosf(p2) * sinf(l2); v2[2] = sinf(p2);
                float plon = (float)st.lon_deg, plat = (float)st.lat_deg;
                for (int i = 1; i <= 16; i++) {
                    float tt = i / 16.0f;
                    float vx = v1[0] + (v2[0] - v1[0]) * tt, vy = v1[1] + (v2[1] - v1[1]) * tt, vz = v1[2] + (v2[2] - v1[2]) * tt;
                    float n = sqrtf(vx * vx + vy * vy + vz * vz);
                    float la = asinf(vz / n) / 0.0174533f, lo = atan2f(vy, vx) / 0.0174533f;
                    int x1, y1, x2, y2;
                    if (gp.seg(plon, plat, lo, la, x1, y1, x2, y2) && (i % 2 == 0))
                        buf_line(x1, y1, x2, y2, 0xFFFF);
                    plon = lo; plat = la;
                }
            }
            int x, y;
            if (gp.project(slon, slat, x, y) > 0.0f) {
                buf_circle(x, y, 6, 0xFFFF);
                buf_line(x - 8, y, x - 6, y, 0xFFFF); buf_line(x + 6, y, x + 8, y, 0xFFFF);
                buf_line(x, y - 8, x, y - 6, 0xFFFF); buf_line(x, y + 6, x, y + 8, 0xFFFF);
            }
        }
        // observer: white diamond + red centre
        int ox, oy;
        if (gp.project((float)st.lon_deg, (float)st.lat_deg, ox, oy) > 0.0f) {
            buf_line(ox, oy - 4, ox + 4, oy, 0xFFFF); buf_line(ox + 4, oy, ox, oy + 4, 0xFFFF);
            buf_line(ox, oy + 4, ox - 4, oy, 0xFFFF); buf_line(ox - 4, oy, ox, oy - 4, 0xFFFF);
            buf_fillcirc(ox, oy, 1, C_RED);
        }
        buf_circle(cx, cy, R, dim_color(MAP_COAST, 45));   // limb
        d.pushImage(bx, by, 96, 96, (const lgfx::rgb565_t *)s_glb);   // one burst: no progressive blink

        // labels on the eight highest satellites (system + PRN, satellite colour)
        d.setTextSize(1);
        for (int i = 0; i < ns && i < 8; i++) {
            float slon, slat;
            sat_lonlat(&sorted[i], phi0, lam0, slon, slat);
            int x, y;
            if (gp.project(slon, slat, x, y) <= 0.0f) continue;
            char lb[8];
            snprintf(lb, sizeof(lb), "%s%d", sorted[i].sys, sorted[i].prn);
            if (x + 3 + (int)strlen(lb) * 6 > bx + 96 || y - 3 < by || y + 8 > by + 96) continue;   // inside the blit: next frame erases it
            d.setTextColor(sys_color(sorted[i].sys));
            d.setCursor(x + 3, y - 3); d.print(lb);
        }
        if (sel) {   // selected label over the blit
            float slon, slat;
            sat_lonlat(sel, phi0, lam0, slon, slat);
            int x, y;
            if (gp.project(slon, slat, x, y) > 0.0f) {
                char lb[10];
                snprintf(lb, sizeof(lb), "%s%d", sel->sys, sel->prn);
                if (x + 7 + (int)strlen(lb) * 6 <= bx + 96 && y - 4 >= by && y + 8 <= by + 96) {
                    d.setTextColor(0xFFFF);
                    d.setCursor(x + 7, y - 4); d.print(lb);
                }
            }
        }
        // right panel: satellite list (5 rows) + selected-satellite data below
        if (do_panel) {
            int px = x0 + 118;
            d.fillRect(px - 2, my0 - 1, (x0 + mw) - px + 3, mh + 2, BG);
            d.setTextSize(1); d.setTextColor(FG, BG); d.setCursor(px, my0 + 1);
            d.print("SATS ^v");
            const int PROWS = 5;
            int start = 0;
            if (sel_idx >= PROWS) start = sel_idx - 2;
            if (ns > PROWS && start > ns - PROWS) start = ns - PROWS;
            if (start < 0) start = 0;
            int ry = my0 + 13;
            for (int r = 0; r < PROWS && start + r < ns; r++) {
                const nucleo_gps_sat_t *s = &sorted[start + r];
                bool issel = (sel_idx == start + r);
                char rb[24];
                snprintf(rb, sizeof(rb), "%s%02d %2d\xc2\xb0%2d", s->sys, s->prn, s->elev, s->snr);
                d.setTextColor(issel ? 0xFFFF : sys_color(s->sys), BG);
                if (issel) { d.setCursor(px, ry); d.print(">"); }
                d.setCursor(px + 7, ry); d.print(rb);
                ry += 10;
            }
            if (sel) {
                const char *band = !strncmp(sel->sys, "GP", 2) ? "L1" : !strncmp(sel->sys, "GL", 2) ? "G1"
                                 : !strncmp(sel->sys, "GA", 2) ? "E1" : !strncmp(sel->sys, "BD", 2) ? "B1" : "L1";
                char fb[32];
                int fy = my0 + mh - 33;
                d.setTextColor(0xFFFF, BG);
                snprintf(fb, sizeof(fb), "%s%02d %s %s", sel->sys, sel->prn, sel->used ? "USED" : "---", band);
                d.setCursor(px, fy); d.print(fb);
                snprintf(fb, sizeof(fb), "EL%3d AZ%3d", sel->elev, sel->azim);
                d.setCursor(px, fy + 11); d.print(fb);
                snprintf(fb, sizeof(fb), "SNR %d dBHz", sel->snr);
                d.setCursor(px, fy + 22); d.print(fb);
            }
        }
    } else {
        buf_circle(cx, cy, R, dim_color(MAP_COAST, 45));   // limb
        d.pushImage(bx, by, 96, 96, (const lgfx::rgb565_t *)s_glb);
    }

    d.setTextSize(1); d.setTextColor(FG, BG);
    char b[48];
    if (!seen) {
        snprintf(b, sizeof(b), "%s", TR5("Nessun segnale GNSS", "No GNSS signal", "Sin señal GNSS", "Pas de signal GNSS", "Kein GNSS-Signal"));
        d.setCursor(cx - (int)strlen(b) * 3, cy); d.print(b);
    } else if (!st.fix) {
        snprintf(b, sizeof(b), "%s", TR5("in attesa del fix...", "waiting for a fix...", "esperando el fix...", "en attente du fix", "warte auf Fix"));
        d.setCursor(cx - (int)strlen(b) * 3, cy); d.print(b);
    }
    {   // redraw-cost telemetry (throttled): proves the refresh time on device
        static int64_t s_last_globe_log_us;
        int64_t now = esp_timer_get_time();
        if (now - s_last_globe_log_us > 10000000) {
            s_last_globe_log_us = now;
            ESP_LOGW("gpsapp", "globe redraw %lld us (rot %.0f%s)", (long long)(now - t_start_us),
                     (double)s_globe_rot, s_view == V_GLOBE && s_globe_auto ? " AUTO" : "");
        }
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
    {   // satellite CSV log state (toggle with 'c')
        nucleo_gps_csv_status_t cs;
        nucleo_gps_csv_status(&cs);
        char cb[24];
        snprintf(cb, sizeof(cb), "CSV %s %ds", cs.enabled ? "ON" : "OFF", cs.interval_s);
        d.setTextColor(cs.enabled ? C_GREEN : MUTED, BG); d.setCursor(152, y0 + 102); d.print(cb);
    }
}

// ---- LoRa view ------------------------------------------------------------------------------------
// Three TAB pages inside the LoRa view: LINK (status + RX log + RSSI sparkline + beacon),
// COMPOSE (type a message, ENTER sends; empty ENTER sends the position packet) and
// CONFIG (freq/SF/BW/CR/power/sync - arrows adjust, ENTER applies live + persists cap.*).
static void view_lora_link(int y0)
{
    nucleo_lora_cfg_t cfg;
    nucleo_lora_cfg_get(&cfg);
    char b[72];
    d.setTextSize(1);
    snprintf(b, sizeof(b), "%.1f MHz SF%d BW%d CR4/%d", (double)cfg.freq_mhz, cfg.sf, cfg.bw_khz, cfg.cr);
    d.setTextColor(FG, BG); d.setCursor(8, y0 + 2); d.print(b);
    snprintf(b, sizeof(b), "%+d dBm sync 0x%02x TX %lu RX %lu", cfg.power_dbm, cfg.sync_word,
             (unsigned long)nucleo_lora_tx_count(), (unsigned long)nucleo_lora_rx_count());
    d.setCursor(8, y0 + 14); d.print(b);
    if (s_beacon_s > 0) {
        int64_t rem = (s_beacon_next_us - esp_timer_get_time()) / 1000000;
        if (rem < 0) rem = 0;
        snprintf(b, sizeof(b), "BEACON %ds #%lu -%llds", s_beacon_s, (unsigned long)s_beacon_count, (long long)rem);
    } else {
        snprintf(b, sizeof(b), "%s", TR5("BEACON off (B)", "BEACON off (B)", "BEACON off (B)", "BEACON off (B)", "BEACON aus (B)"));
    }
    d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 26); d.print(b);
    if (s_lora_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(8, y0 + 37); d.print(s_lora_status); }
    // RSSI sparkline of the last 24 received packets
    d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 48); d.print("RSSI");
    if (s_rssi_n == 0) {
        d.setCursor(44, y0 + 48);
        d.print(TR5("ancora nessun pacchetto", "no packets yet", "aun sin paquetes", "aucun paquet", "noch keine Pakete"));
    } else {
        int base = y0 + 62;
        d.drawLine(38, base, 38 + 24 * 8, base, dim_color(MUTED, 60));
        for (int i = 0; i < s_rssi_n; i++) {
            int h = (s_rssi_hist[i] + 120) * 14 / 90;
            if (h < 1) h = 1;
            if (h > 14) h = 14;
            unsigned short col = s_rssi_hist[i] > -90 ? C_GREEN : s_rssi_hist[i] > -110 ? C_YELLOW : MUTED;
            d.fillRect(40 + i * 8, base - h, 4, h, col);
        }
    }
    // packet log (newest first): time, RSSI, SNR, text
    if (s_rxlog_n == 0) {
        d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 70);
        d.print(TR5("(nessuna attivit\xc3\xa0 RX - ascolto in corso)", "(no RX activity - listening)", "(sin actividad RX - escuchando)", "(aucune activit\xc3\xa9 RX)", "(keine RX-Aktivit\xc3\xa4t)"));
    } else {
        for (int i = 0; i < s_rxlog_n && i < 3; i++) {
            const LoraLog &e = s_rxlog[i];
            char tb[64];
            snprintf(tb, sizeof(tb), "%02lu:%02lu %+d %+.1f %s",
                     (unsigned long)((e.t_s / 60) % 60), (unsigned long)(e.t_s % 60),
                     e.rssi, e.snr / 10.0, e.text);
            d.setTextColor(FG, BG); d.setCursor(8, y0 + 68 + i * 10); d.print(tb);
        }
    }
}

static void view_lora_compose(int y0)
{
    d.setTextSize(1);
    d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 2);
    d.print(TR5("Scrivi - INTRO invia (vuoto = posizione GPS)", "Type - ENTER sends (empty = GPS position)",
                "Escribe - INTRO envia (vacio = posicion GPS)", "Ecris - ENTREE envoie", "Tippen - ENTER sendet"));
    int len = (int)strlen(s_compose);
    char line[42];
    d.setTextColor(FG, BG);
    snprintf(line, sizeof(line), "%.*s", 39, s_compose);
    d.setCursor(8, y0 + 16); d.print(line);
    if (len > 39) {
        snprintf(line, sizeof(line), "%.*s", 39, s_compose + 39);
        d.setCursor(8, y0 + 27); d.print(line);
    }
    int cxp = 8 + (len >= 39 ? (len - 39) : len) * 6;
    int cyp = y0 + (len >= 39 ? 27 : 16);
    d.setCursor(cxp, cyp); d.print("_");
    if (s_lora_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(8, y0 + 48); d.print(s_lora_status); }
    d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 66);
    d.print(TR5("massimo 48 caratteri", "48 chars max", "maximo 48 caracteres", "48 car. max", "max. 48 Zeichen"));
}

static void view_lora_config(int y0)
{
    d.setTextSize(1);
    static const char *ROWS[6] = { "Frec.", "SF", "BW", "CR", "Pot.", "Sync" };
    char vb[28], lb[40];
    for (int i = 0; i < 6; i++) {
        bool sel = (i == s_cfg_row);
        switch (i) {
            case 0: snprintf(vb, sizeof(vb), "%.1f MHz", (double)s_cfg_edit.freq_mhz); break;
            case 1: snprintf(vb, sizeof(vb), "SF%d", s_cfg_edit.sf); break;
            case 2: snprintf(vb, sizeof(vb), "%d kHz", s_cfg_edit.bw_khz); break;
            case 3: snprintf(vb, sizeof(vb), "4/%d", s_cfg_edit.cr); break;
            case 4: snprintf(vb, sizeof(vb), "%+d dBm", s_cfg_edit.power_dbm); break;
            default: snprintf(vb, sizeof(vb), "0x%02x %s", s_cfg_edit.sync_word,
                              s_cfg_edit.sync_word == 0x34 ? "public" : s_cfg_edit.sync_word == 0x12 ? "private" : ""); break;
        }
        snprintf(lb, sizeof(lb), "%s %s", ROWS[i], vb);
        d.setTextColor(sel ? 0xFFFF : MUTED, BG);
        if (sel) { d.setCursor(4, y0 + 4 + i * 13); d.print(">"); }
        d.setCursor(14, y0 + 4 + i * 13); d.print(lb);
    }
    if (s_cfg_row == 0) {   // frequency presets hint
        d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 86);
        d.print(TR5("INTRO: 868.1 / 915 / 923.2", "ENTER: 868.1 / 915 / 923.2", "INTRO: 868.1 / 915 / 923.2", "ENTREE: 868.1 / 915 / 923.2", "ENTER: 868.1 / 915 / 923.2"));
    }
    if (s_lora_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(150, y0 + 86); d.print(s_lora_status); }
}

static void view_lora(int top, int h, int y0)
{
    (void)top; (void)h;
    d.setTextSize(1);
    if (!nucleo_lora_present()) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 4);
        d.print(TR5("SX1262 non rilevato - Cap LoRa-1262 montata?", "SX1262 not detected - is the Cap LoRa-1262 fitted?",
                    "SX1262 no detectado: ¿esta montada la Cap LoRa-1262?", "SX1262 non detecte", "SX1262 nicht erkannt"));
        return;
    }
    switch (s_lora_page) {
        case LP_COMPOSE: view_lora_compose(y0); break;
        case LP_CONFIG:  view_lora_config(y0); break;
        default:         view_lora_link(y0); break;
    }
}

static void draw(void)
{
    {
        int hk = s_view * 10 + (s_view == V_LORA ? s_lora_page : 0);
        if (s_hint_view != hk) {
            s_hint_view = hk;
            const char *hint;
            if (s_view == V_GLOBE)
                hint = TR5("INTRO auto  \xe2\x86\x90\xe2\x86\x92 gira  \xe2\x86\x91\xe2\x86\x93 sat  \xe2\x8c\xab centro",
                           "ENTER auto  \xe2\x86\x90\xe2\x86\x92 spin  \xe2\x86\x91\xe2\x86\x93 sat  \xe2\x8c\xab centre",
                           "INTRO auto  \xe2\x86\x90\xe2\x86\x92 gira  \xe2\x86\x91\xe2\x86\x93 sat  \xe2\x8c\xab centro",
                           "ENTER auto  \xe2\x86\x90\xe2\x86\x92 tourne \xe2\x86\x91\xe2\x86\x93 sat  \xe2\x8c\xab centre",
                           "ENTER auto  \xe2\x86\x90\xe2\x86\x92 drehen \xe2\x86\x91\xe2\x86\x93 Sat  \xe2\x8c\xab Mitte");
            else if (s_view == V_LORA && s_lora_page == LP_COMPOSE)
                hint = TR5("scrivi  INTRO invia  \xe2\x8c\xab cancella  esc indietro",
                           "type  ENTER send  \xe2\x8c\xab delete  esc back",
                           "escribe  INTRO envia  \xe2\x8c\xab borra  esc vuelve",
                           "ecris  ENTREE envoi  \xe2\x8c\xab efface  esc retour",
                           "tippen  ENTER senden  \xe2\x8c\xab loschen  esc zuruck");
            else if (s_view == V_LORA && s_lora_page == LP_CONFIG)
                hint = TR5("\xe2\x86\x91\xe2\x86\x93 riga  \xe2\x86\x90\xe2\x86\x92 valore  INTRO salva",
                           "\xe2\x86\x91\xe2\x86\x93 row  \xe2\x86\x90\xe2\x86\x92 value  ENTER save",
                           "\xe2\x86\x91\xe2\x86\x93 fila  \xe2\x86\x90\xe2\x86\x92 valor  INTRO guarda",
                           "\xe2\x86\x91\xe2\x86\x93 ligne \xe2\x86\x90\xe2\x86\x92 valeur ENTREE sauve",
                           "\xe2\x86\x91\xe2\x86\x93 Zeile \xe2\x86\x90\xe2\x86\x92 Wert ENTER speichern");
            else if (s_view == V_LORA)
                hint = TR5("TAB pagine  INTRO pos  B beacon  esc esci",
                           "TAB pages  ENTER pos  B beacon  esc back",
                           "TAB paginas  INTRO posicion  B beacon  esc salir",
                           "TAB pages  ENTREE pos  B beacon  esc retour",
                           "TAB Seiten ENTER Pos  B Beacon esc zuruck");
            else
                hint = TR5("INTRO zoom+  \xe2\x8c\xab zoom-  tab vista  esc esci",
                           "ENTER zoom+  \xe2\x8c\xab zoom-  tab view   esc back",
                           "INTRO zoom+  \xe2\x8c\xab zoom-  tab vista  esc salir",
                           "ENTER zoom+  \xe2\x8c\xab zoom-  tab vue    esc retour",
                           "ENTER zoom+  \xe2\x8c\xab zoom-  tab Ansicht esc zurueck");
            nucleo_app_set_hint(hint);
        }
    }
    int top = nucleo_app_content_top(), h = nucleo_app_content_height();
    // Globe same-view frames skip the clear: the disc blits atomically over the old
    // one, and clearing first would blank the screen for the whole ~70ms render
    // (the perceived continuous blink). Panel/legend areas erase themselves when
    // they do repaint; everything else in the blit bbox is BG-filled in-buffer.
    if (s_view != V_GLOBE || s_drawn_view != V_GLOBE) d.fillRect(0, top, W, h, BG);
    s_drawn_view = s_view;
    char rt[40];
    nucleo_gps_state_t st; bool seen = nucleo_gps_get(&st);
    if (s_view == V_GLOBE)
        snprintf(rt, sizeof(rt), "%s %s %s", view_name(s_view), s_globe_auto ? "AUTO" : "MAN",
                 !seen ? "NO GNSS" : st.fix ? "FIX" : "...");
    else if (s_view == V_MAP && s_zoom > 0)
        snprintf(rt, sizeof(rt), "%s x%d %s", view_name(s_view), (int)(360.0f / ZSPAN[s_zoom] + 0.5f),
                 !seen ? "NO GNSS" : st.fix ? "FIX" : "...");
    else
        snprintf(rt, sizeof(rt), "%s %s", view_name(s_view),
                 !seen ? "NO GNSS" : st.fix ? "FIX" : "...");
    int y0 = app_ui_title(TR5("GPS e LoRa", "GPS & LoRa", "GPS y LoRa", "GPS et LoRa", "GPS und LoRa"),
                          nucleo_lora_present() || seen ? C_GREEN : C_YELLOW, rt);
    switch (s_view) {
        case V_MAP:  view_map(top, h, y0);  break;
        case V_GLOBE: view_globe(top, h, y0); break;
        case V_SKY:  view_sky(top, h, y0);  break;
        case V_DATA: view_data(top, h, y0); break;
        default:     view_lora(top, h, y0); break;
    }
    s_last_key = state_key(); s_key_set = true;   // what is on screen now is the reference
}

// ---- input --------------------------------------------------------------------------------------
static void cycle(int dir)
{
    s_view = (s_view + dir + V_COUNT) % V_COUNT;
    if (s_view == V_LORA) s_lora_page = LP_LINK;
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void tab(void)
{
    if (s_view == V_LORA) {
        s_lora_page = (s_lora_page + 1) % 3;
        if (s_lora_page == LP_CONFIG) nucleo_lora_cfg_get(&s_cfg_edit);
        s_lora_status[0] = 0;
        s_last_draw_us = 0;
        nucleo_app_request_draw();
        return;
    }
    cycle(+1);
}
static void zoom_in(void)
{
    s_zoom = (s_zoom >= ZMAX) ? 0 : s_zoom + 1;   // past the maximum scale, wrap to the world
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void zoom_out(void)
{
    if (s_zoom > 0) s_zoom--;
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void adj_cfg(int dir);   // fwd: back() adjusts config rows with LEFT
static bool back(int key)
{
    if (key == NK_BACK && s_view == V_LORA && s_lora_page != LP_LINK) {
        s_lora_page = LP_LINK; s_last_draw_us = 0; nucleo_app_request_draw(); return true;   // Esc: sub-page -> LINK
    }
    if (key == NK_LEFT) {
        if (s_view == V_MAP) { zoom_out(); return true; }   // LEFT: opposite of ENTER on the map
        if (s_view == V_GLOBE) {                            // LEFT: spin the globe back
            s_globe_rot -= 6.0f; s_last_draw_us = 0; nucleo_app_request_draw(); return true;
        }
        if (s_view == V_LORA && s_lora_page == LP_CONFIG) { adj_cfg(-1); return true; }
        if (s_view == V_LORA && s_lora_page == LP_COMPOSE) {
            size_t L = strlen(s_compose);
            if (L) s_compose[L - 1] = 0;
            nucleo_app_request_draw();
            return true;
        }
        cycle(-1); return true;
    }
    return false;   // Esc (NK_BACK) falls through: the framework closes the app
}
static void do_send(const char *txt)
{
    if (!nucleo_lora_present()) {
        snprintf(s_lora_status, sizeof(s_lora_status), "%s", "SX1262 absent");
        nucleo_app_request_draw(); return;
    }
    esp_err_t e = nucleo_lora_send((const uint8_t *)txt, strlen(txt));
    snprintf(s_lora_status, sizeof(s_lora_status), "%s (%d B)", e == ESP_OK ? "TX OK" : "TX FAIL", (int)strlen(txt));
    nucleo_app_request_draw();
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
    do_send(pkt);
}
static void adj_cfg(int dir)
{
    nucleo_lora_cfg_t *c = &s_cfg_edit;
    switch (s_cfg_row) {
        case 0:
            c->freq_mhz += dir * 0.1f;
            if (c->freq_mhz < 860.0f) c->freq_mhz = 860.0f;
            if (c->freq_mhz > 930.0f) c->freq_mhz = 930.0f;
            c->freq_mhz = roundf(c->freq_mhz * 10.0f) / 10.0f;
            break;
        case 1: c->sf += dir; if (c->sf < 7) c->sf = 7; if (c->sf > 12) c->sf = 12; break;
        case 2: {
            static const int BWS[3] = { 125, 250, 500 };
            int idx = 0;
            for (int i = 0; i < 3; i++) if (BWS[i] == c->bw_khz) idx = i;
            c->bw_khz = BWS[(idx + dir + 3) % 3];
            break;
        }
        case 3: c->cr += dir; if (c->cr < 5) c->cr = 5; if (c->cr > 8) c->cr = 8; break;
        case 4: c->power_dbm += dir; if (c->power_dbm < -9) c->power_dbm = -9; if (c->power_dbm > 22) c->power_dbm = 22; break;
        default: c->sync_word = (c->sync_word == 0x34) ? 0x12 : 0x34; break;
    }
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void apply_cfg(void)
{
    esp_err_t e = nucleo_lora_reconfigure(&s_cfg_edit);
    if (e == ESP_OK) {
        bool g = true; float f; int pw, sf, bw, cr, sy, pre;
        nucleo_lora_cfg_t cur;
        nucleo_lora_cfg_get(&cur);   // the sanitised cfg actually applied
        nucleo_prefs_load_cap(&g, &f, &pw, &sf, &bw, &cr, &sy, &pre);
        nucleo_prefs_save_cap(g, cur.freq_mhz, cur.power_dbm, cur.sf, cur.bw_khz, cur.cr, cur.sync_word, cur.preamble);
        snprintf(s_lora_status, sizeof(s_lora_status), "%s", "GUARDADO");
    } else {
        snprintf(s_lora_status, sizeof(s_lora_status), "ERROR %d", (int)e);
    }
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void on_key(int key, char ch)
{
    // Map view: ENTER (and RIGHT) zoom in on the position focus, backspace (the
    // physical ⌫ key arrives as ch=='\\b' / NK_DEL) zooms back out.
    if (s_view == V_MAP) {
        if (key == NK_ENTER || key == NK_RIGHT) { zoom_in(); return; }
        if (ch == '\b' || key == NK_DEL) { zoom_out(); return; }
    }
    if (s_view == V_GLOBE) {
        if (key == NK_RIGHT) { s_globe_rot += 6.0f; if (s_globe_rot >= 360.0f) s_globe_rot -= 360.0f; s_last_draw_us = 0; nucleo_app_request_draw(); return; }
        if (key == NK_ENTER) { s_globe_auto = !s_globe_auto; s_last_draw_us = 0; nucleo_app_request_draw(); return; }
        if (ch == '\b' || key == NK_DEL) { s_globe_rot = 0; s_globe_auto = true; s_last_draw_us = 0; nucleo_app_request_draw(); return; }
        if (key == NK_UP || key == NK_DOWN) {
            nucleo_gps_sat_t list[48];
            int ns = globe_sat_list(list);
            if (ns > 0) {
                int idx = -1;
                for (int i = 0; i < ns; i++) if (sat_key(&list[i]) == s_globe_selkey) { idx = i; break; }
                int nx = (idx < 0) ? (key == NK_DOWN ? 0 : ns - 1)
                                   : (idx + (key == NK_DOWN ? 1 : -1) + ns) % ns;
                s_globe_selkey = sat_key(&list[nx]);
                s_globe_auto = false;   // pause the spin so the selection can be read
                s_last_draw_us = 0;
                nucleo_app_request_draw();
            }
            return;
        }
    }
    if (s_view == V_LORA) {
        if (s_lora_page == LP_COMPOSE) {
            if (key == NK_ENTER) {
                if (s_compose[0]) { do_send(s_compose); s_compose[0] = 0; }
                else send_test();   // empty message = position packet
                return;
            }
            if (ch == '\b' || key == NK_DEL) {
                size_t L = strlen(s_compose);
                if (L) s_compose[L - 1] = 0;
                s_lora_status[0] = 0;
                nucleo_app_request_draw();
                return;
            }
            if (key == NK_RIGHT) {
                size_t L = strlen(s_compose);
                if (L < sizeof(s_compose) - 1) { s_compose[L] = ' '; s_compose[L + 1] = 0; }
                nucleo_app_request_draw();
                return;
            }
            if (ch >= 32 && ch < 127) {
                size_t L = strlen(s_compose);
                if (L < sizeof(s_compose) - 1) { s_compose[L] = ch; s_compose[L + 1] = 0; s_lora_status[0] = 0; }
                nucleo_app_request_draw();
            }
            return;   // composing swallows other keys (Esc handled by back())
        }
        if (s_lora_page == LP_CONFIG) {
            if (key == NK_UP) { s_cfg_row = (s_cfg_row + 5) % 6; nucleo_app_request_draw(); return; }
            if (key == NK_DOWN) { s_cfg_row = (s_cfg_row + 1) % 6; nucleo_app_request_draw(); return; }
            if (key == NK_LEFT) { adj_cfg(-1); return; }
            if (key == NK_RIGHT) { adj_cfg(+1); return; }
            if (key == NK_ENTER) {
                if (s_cfg_row == 0) {   // frequency presets 868.1 / 915.0 / 923.2
                    static const float PRE[3] = { 868.1f, 915.0f, 923.2f };
                    float nx = PRE[0];
                    for (int i = 0; i < 3; i++) if (PRE[i] > s_cfg_edit.freq_mhz + 0.05f) { nx = PRE[i]; break; }
                    s_cfg_edit.freq_mhz = nx;
                    nucleo_app_request_draw();
                } else apply_cfg();
                return;
            }
            return;
        }
        // LINK page
        if (key == NK_ENTER) { send_test(); return; }
        if (ch == 'b' || ch == 'B') {
            static const int BI[4] = { 0, 10, 30, 60 };
            for (int i = 0; i < 4; i++) if (BI[i] == s_beacon_s) { s_beacon_s = BI[(i + 1) % 4]; break; }
            if (s_beacon_s > 0) s_beacon_next_us = esp_timer_get_time() + (int64_t)s_beacon_s * 1000000;
            s_last_draw_us = 0;
            nucleo_app_request_draw();
            return;
        }
        if (key == NK_RIGHT) { cycle(+1); return; }
        // letters m/g/s/d fall through to the view switch below
    }
    if (key == NK_RIGHT) { cycle(+1); return; }
    if (s_view == V_DATA && (ch == 'c' || ch == 'C')) {   // toggle the satellite CSV log
        nucleo_gps_csv_status_t cs;
        nucleo_gps_csv_status(&cs);
        nucleo_gps_csv_set(!cs.enabled, 0);
        s_last_draw_us = 0;
        nucleo_app_request_draw();
        return;
    }
    switch (ch) {
        case 'm': case 'M': s_view = V_MAP; break;
        case 'g': case 'G': s_view = V_GLOBE; break;
        case 's': case 'S': s_view = V_SKY; break;
        case 'd': case 'D': s_view = V_DATA; break;
        case 'l': case 'L': s_view = V_LORA; break;
        default: return;
    }
    if (s_view == V_LORA) s_lora_page = LP_LINK;
    s_last_draw_us = 0;
    nucleo_app_request_draw();
}
static void enter(void)
{
    s_view = V_MAP;
    s_zoom = 0;
    s_globe_rot = 0; s_globe_auto = true; s_last_rot_us = 0; s_globe_selkey = 0; s_hint_view = -1;
    s_lora_page = LP_LINK; s_compose[0] = 0; s_beacon_s = 0; s_cfg_row = 0;
    s_last_draw_us = 0;
    s_key_set = false;   // force a first paint even if the state matches an older session
    nucleo_gps_init();   // idempotent: starts the UART task if the boot skipped it (e.g. solo)
    nucleo_lora_init(NULL, nucleo_kbd_i2c_bus());   // idempotent; enables the PI4IOE RF switch
    nucleo_app_set_hint(TR5("INTRO zoom+  \xe2\x8c\xab zoom-  tab vista  esc esci",
                            "ENTER zoom+  \xe2\x8c\xab zoom-  tab view   esc back",
                            "INTRO zoom+  \xe2\x8c\xab zoom-  tab vista  esc salir",
                            "ENTER zoom+  \xe2\x8c\xab zoom-  tab vue    esc retour",
                            "ENTER zoom+  \xe2\x8c\xab zoom-  tab Ansicht esc zurueck"));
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
