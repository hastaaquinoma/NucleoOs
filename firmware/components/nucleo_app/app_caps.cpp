// Caps EXT — control menu for the Cardputer ADV Cap modules: whichever Cap is
// fitted (LoRa-1262 SX1262+GNSS, or CC1101 & NFC with CC1101 sub-GHz + ST25R3916
// NFC) is identified first (DETECT page, probe evidence), then controlled:
// NFC page polls ISO14443A tags and reads MIFARE Classic block 0; SUB page
// configures the CC1101 (freq/baud/power/modulation), transmits test packets
// and listens with RSSI/LQI/CRC reporting. TAB cycles pages.
#include "nucleo_app.h"
#include "app_ui.h"
#include "launcher_theme.h"
#include "nucleo_i18n.h"
#include "nucleo_cap.h"
#include "nucleo_gps.h"
#include "nucleo_lora.h"
#include "nucleo_cc1101.h"
#include "nucleo_nfc.h"
#include "nucleo_kbd.h"
#include "esp_timer.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_gfx.h"

enum { CP_DETECT, CP_NFC, CP_SUB, CP_COUNT };
static int s_page;
static nucleo_cap_info_t s_info;
static bool s_scanned;

// NFC state
static nucleo_nfc_tag_t s_tag;
static bool s_tag_ok;
static uint8_t s_blk0[16];
static bool s_blk0_ok;
static char s_nfc_status[48] = "";

// Sub-1GHz state
static nucleo_cc1101_cfg_t s_sub_cfg;
static bool s_sub_inited;
static int s_sub_row;   // 0 freq 1 baud 2 power 3 modulation
static bool s_sub_rx;
static char s_sub_status[48] = "";
static char s_rx_text[48] = "";
static int s_rx_rssi_x2, s_rx_lqi;
static bool s_rx_crc, s_rx_have;
static uint32_t s_sub_txcount;

static int64_t s_last_poll_us;
static int64_t s_last_scan_us;
static int s_hint_page = -1;

static const char *page_name(int p)
{
    switch (p) {
        case CP_NFC: return "NFC";
        case CP_SUB: return TR5("Sub-1GHz", "Sub-1GHz", "Sub-1GHz", "Sub-1GHz", "Sub-1GHz");
        default:     return TR5("Rileva", "Detect", "Detectar", "Detecter", "Erkennen");
    }
}
static const char *kind_label(nucleo_cap_kind_t k)
{
    switch (k) {
        case CAP_KIND_LORA_GNSS:  return "Cap LoRa-1262";
        case CAP_KIND_CC1101_NFC: return "Cap CC1101 & NFC";
        case CAP_KIND_UNKNOWN:    return TR5("Sconosciuto", "Unknown", "Desconocido", "Inconnu", "Unbekannt");
        default:                  return TR5("Nessuno", "None fitted", "Ninguno", "Aucun", "Keiner");
    }
}

static void scan_detect(void)
{
    nucleo_cap_detect(nucleo_kbd_i2c_bus(), &s_info);
    s_scanned = true;
    if (s_sub_rx && s_sub_inited) nucleo_cc1101_rx_start();   // detection idles the CC1101: resume listening
    nucleo_app_request_draw();
}

static const char *tag_type_guess(const nucleo_nfc_tag_t *t)
{
    if (t->sak == 0x08) return "MIFARE Classic 1K";
    if (t->sak == 0x18) return "MIFARE Classic 4K";
    if (t->sak == 0x00 && t->atqa == 0x0044) return "MIFARE Ultralight/NTAG";
    if (t->sak == 0x20) return "ISO14443-4 / DESFire?";
    if (t->sak & 0x04) return "cascade (multi-level)";
    return "ISO14443A";
}

static void do_nfc_scan(void)
{
    if (s_info.kind != CAP_KIND_CC1101_NFC) return;
    if (!nucleo_nfc_present()) {
        if (nucleo_nfc_init() != ESP_OK) {
            snprintf(s_nfc_status, sizeof(s_nfc_status), "%s", "NFC init FAIL");
            s_tag_ok = false;
            nucleo_app_request_draw();
            return;
        }
    }
    nucleo_nfc_tag_t tag;
    esp_err_t e = nucleo_nfc_poll_tag(&tag, false);
    s_blk0_ok = false;
    if (e == ESP_OK) {
        s_tag = tag;
        s_tag_ok = true;
        snprintf(s_nfc_status, sizeof(s_nfc_status), "%s", tag.collision ? "COLLISION" : "OK");
        if ((tag.sak & 0x08) && tag.uid_len >= 4) {   // MIFARE Classic family: try block 0
            uint8_t blk[16];
            if (nucleo_nfc_mifare_read(0, &tag, blk) == ESP_OK) {
                memcpy(s_blk0, blk, 16);
                s_blk0_ok = true;
            }
        }
    } else {
        s_tag_ok = false;
        snprintf(s_nfc_status, sizeof(s_nfc_status), "%s", e == ESP_ERR_NOT_FOUND ? "sin tarjeta" : "error");
    }
    s_last_scan_us = esp_timer_get_time();
    nucleo_app_request_draw();
}

static void sub_row_adj(int dir)
{
    if (!s_sub_inited) return;
    switch (s_sub_row) {
        case 0: {
            float f = s_sub_cfg.freq_mhz + dir * 0.1f;
            if (f < 300.0f) f = 300.0f;
            if (f > 928.0f) f = 928.0f;
            f = roundf(f * 10.0f) / 10.0f;
            if (nucleo_cc1101_set_freq(f) == ESP_OK) s_sub_cfg.freq_mhz = f;
            break;
        }
        case 1: {
            static const int BAUDS[5] = { 1200, 2400, 4800, 9600, 38400 };
            int idx = 1;
            for (int i = 0; i < 5; i++) if (BAUDS[i] == s_sub_cfg.baud) idx = i;
            int nx = BAUDS[(idx + dir + 5) % 5];
            if (nucleo_cc1101_set_bitrate(nx) == ESP_OK) s_sub_cfg.baud = nx;
            break;
        }
        case 2: {
            static const int PWRS[8] = { -30, -20, -15, -10, 0, 5, 7, 10 };
            int idx = 7;
            for (int i = 0; i < 8; i++) if (PWRS[i] == s_sub_cfg.power_dbm) idx = i;
            int nx = PWRS[(idx + dir + 8) % 8];
            if (nucleo_cc1101_set_power(nx) == ESP_OK) s_sub_cfg.power_dbm = nx;
            break;
        }
        default: {
            int nx = s_sub_cfg.modulation ? 0 : 1;
            if (nucleo_cc1101_set_modulation(nx) == ESP_OK) s_sub_cfg.modulation = nx;
            break;
        }
    }
    s_last_poll_us = 0;
    nucleo_app_request_draw();
}

static void sub_tx_test(void)
{
    if (!s_sub_inited) return;
    nucleo_cc1101_idle();
    char pkt[48];
    snprintf(pkt, sizeof(pkt), "NUCLEOOS SUB1G #%lu %.1fMHz", (unsigned long)s_sub_txcount, (double)s_sub_cfg.freq_mhz);
    esp_err_t e = nucleo_cc1101_tx((const uint8_t *)pkt, strlen(pkt));
    if (e == ESP_OK) s_sub_txcount++;
    snprintf(s_sub_status, sizeof(s_sub_status), "%s (%d B)", e == ESP_OK ? "TX OK" : "TX FAIL", (int)strlen(pkt));
    nucleo_app_request_draw();
}

static void sub_toggle_rx(void)
{
    if (!s_sub_inited) return;
    s_sub_rx = !s_sub_rx;
    if (s_sub_rx) {
        nucleo_cc1101_rx_start();
        snprintf(s_sub_status, sizeof(s_sub_status), "%s", "RX...");
    } else {
        nucleo_cc1101_idle();
        s_sub_status[0] = 0;
    }
    s_last_poll_us = 0;
    nucleo_app_request_draw();
}

// ---- pages ---------------------------------------------------------------------------------------
static void ev_row(int x, int y, const char *label, const char *value, bool good)
{
    d.setTextSize(1); d.setTextColor(MUTED, BG); d.setCursor(x, y); d.print(label);
    d.setTextColor(good ? C_GREEN : FG, BG); d.setCursor(x + 86, y); d.print(value);
}
static void view_detect(int y0)
{
    char b[64];
    d.setTextSize(2); d.setTextColor(s_info.kind == CAP_KIND_NONE ? C_YELLOW : C_GREEN, BG);
    d.setCursor(8, y0 + 2); d.print(kind_label(s_info.kind));
    d.setTextSize(1);
    int y = y0 + 26;
    ev_row(8, y, "PI4IOE 0x43", s_info.pi4ioe_ack ? "ACK" : "-", s_info.pi4ioe_ack); y += 12;
    {
        nucleo_gps_state_t gs;
        bool gseen = nucleo_gps_get(&gs);
        snprintf(b, sizeof(b), "%s", gseen ? (gs.fix ? "fix" : "sin fix") : "-");
        ev_row(8, y, TR5("GNSS", "GNSS", "GNSS", "GNSS", "GNSS"), b, gseen && gs.fix); y += 12;
        snprintf(b, sizeof(b), "%s", s_info.sx1262_ok ? "presente" : "-");
        ev_row(8, y, "SX1262", b, s_info.sx1262_ok); y += 12;
    }
    snprintf(b, sizeof(b), "%s", s_info.cc1101_ok ? "v0x14 OK" : "-");
    ev_row(8, y, "CC1101", b, s_info.cc1101_ok); y += 12;
    snprintf(b, sizeof(b), "%s", s_info.nfc_ok ? "tipo 5 OK" : "-");
    ev_row(8, y, "ST25R3916", b, s_info.nfc_ok); y += 12;
    d.setTextColor(MUTED, BG); d.setCursor(8, y + 4);
    d.print(TR5("INTRO re-scansiona", "ENTER re-scan", "INTRO reescanea", "ENTREE re-scan", "ENTER erneut scannen"));
    (void)s_scanned;
}

static void view_nfc_page(int y0)
{
    d.setTextSize(1);
    if (s_info.kind != CAP_KIND_CC1101_NFC || !s_info.nfc_ok) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 4);
        d.print(TR5("Cap NFC non rilevato - monta il Cap CC1101 & NFC",
                    "NFC cap not detected - fit the Cap CC1101 & NFC",
                    "Cap NFC no detectado: monta la Cap CC1101 y NFC",
                    "Cap NFC non detecte", "NFC-Cap nicht erkannt"));
        return;
    }
    if (!s_tag_ok) {
        d.setTextColor(FG, BG); d.setCursor(8, y0 + 4);
        d.print(TR5("Avvicina una scheda NFC-A...", "Hold an NFC-A card near the cap...",
                    "Acerca una tarjeta NFC-A...", "Approchez une carte NFC-A...", "NFC-A-Karte anhalten..."));
        if (s_nfc_status[0]) { d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 20); d.print(s_nfc_status); }
        return;
    }
    char b[72];
    // UID as spaced hex
    int o = snprintf(b, sizeof(b), "UID ");
    for (int i = 0; i < s_tag.uid_len; i++) o += snprintf(b + o, sizeof(b) - o, "%02X%s", s_tag.uid[i], i + 1 < s_tag.uid_len ? " " : "");
    d.setTextColor(0xFFFF, BG); d.setTextSize(2); d.setCursor(8, y0 + 2); d.print(b);
    d.setTextSize(1);
    snprintf(b, sizeof(b), "%s  ATQA %04X SAK %02X", tag_type_guess(&s_tag), s_tag.atqa, s_tag.sak);
    d.setTextColor(FG, BG); d.setCursor(8, y0 + 26); d.print(b);
    if (s_tag.collision) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 38); d.print("COLLISION - una sola tarjeta");
    }
    if (s_blk0_ok) {
        char hb[40];
        int ho = snprintf(hb, sizeof(hb), "B0 ");
        for (int i = 0; i < 16; i++) ho += snprintf(hb + ho, sizeof(hb) - ho, "%02X", s_blk0[i]);
        d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 52); d.print(hb);
        char pb[40];
        int po = snprintf(pb, sizeof(pb), "   ");
        for (int i = 0; i < 16; i++) po += snprintf(pb + po, sizeof(pb) - po, "%c", (s_blk0[i] >= 32 && s_blk0[i] < 127) ? s_blk0[i] : '.');
        d.setCursor(8, y0 + 64); d.print(pb);
    } else if ((s_tag.sak & 0x08)) {
        d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 52); d.print("MIFARE: sin llave por defecto");
    }
    if (s_nfc_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(8, y0 + 82); d.print(s_nfc_status); }
}

static void view_sub(int y0)
{
    d.setTextSize(1);
    if (s_info.kind != CAP_KIND_CC1101_NFC || !s_info.cc1101_ok) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 4);
        d.print(TR5("Cap CC1101 non rilevato - monta il Cap CC1101 & NFC",
                    "CC1101 cap not detected - fit the Cap CC1101 & NFC",
                    "Cap CC1101 no detectado: monta la Cap CC1101 y NFC",
                    "Cap CC1101 non detecte", "CC1101-Cap nicht erkannt"));
        return;
    }
    if (!s_sub_inited) {
        d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 4); d.print("CC1101 init...");
        return;
    }
    static const char *ROWS[4] = { "Freq", "Baud", "Pot.", "Mod" };
    char vb[28], lb[40];
    for (int i = 0; i < 4; i++) {
        bool sel = (i == s_sub_row);
        switch (i) {
            case 0: snprintf(vb, sizeof(vb), "%.1f MHz", (double)s_sub_cfg.freq_mhz); break;
            case 1: snprintf(vb, sizeof(vb), "%d bps", s_sub_cfg.baud); break;
            case 2: snprintf(vb, sizeof(vb), "%+d dBm", s_sub_cfg.power_dbm); break;
            default: snprintf(vb, sizeof(vb), "%s", s_sub_cfg.modulation ? "GFSK" : "2-FSK"); break;
        }
        snprintf(lb, sizeof(lb), "%s %s", ROWS[i], vb);
        d.setTextColor(sel ? 0xFFFF : MUTED, BG);
        if (sel) { d.setCursor(4, y0 + 4 + i * 13); d.print(">"); }
        d.setCursor(14, y0 + 4 + i * 13); d.print(lb);
    }
    int y = y0 + 60;
    if (s_sub_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(8, y); d.print(s_sub_status); y += 12; }
    if (s_rx_have) {
        char rb[64];
        snprintf(rb, sizeof(rb), "RX %+.1f dBm LQI%d %s", s_rx_rssi_x2 / 2.0, s_rx_lqi, s_rx_crc ? "CRCok" : "CRC!");
        d.setTextColor(FG, BG); d.setCursor(8, y); d.print(rb); y += 11;
        d.setTextColor(MUTED, BG); d.setCursor(8, y); d.print(s_rx_text);
    } else if (s_sub_rx) {
        d.setTextColor(MUTED, BG); d.setCursor(8, y); d.print("RX escuchando...");
    }
}

// ---- app plumbing ---------------------------------------------------------------------------------
static const char *caps_hint(void)
{
    switch (s_page) {
        case CP_NFC: return TR5("INTRO escanea  TAB pagina  esc salir", "ENTER scan  TAB page  esc back",
                                "INTRO escanea  TAB pagina  esc salir", "ENTREE scan  TAB page  esc retour",
                                "ENTER scannen  TAB Seite  esc zuruck");
        case CP_SUB: return TR5("INTRO TX  R RX  \\xe2\\x86\\x91\\xe2\\x86\\x93 fila  \\xe2\\x86\\x90\\xe2\\x86\\x92 valor",
                                "ENTER TX  R RX  \\xe2\\x86\\x91\\xe2\\x86\\x93 row  \\xe2\\x86\\x90\\xe2\\x86\\x92 value",
                                "INTRO TX  R RX  \\xe2\\x86\\x91\\xe2\\x86\\x93 fila  \\xe2\\x86\\x90\\xe2\\x86\\x92 valor",
                                "ENTREE TX  R RX  \\xe2\\x86\\x91\\xe2\\x86\\x93 ligne \\xe2\\x86\\x90\\xe2\\x86\\x92 valeur",
                                "ENTER TX  R RX  \\xe2\\x86\\x91\\xe2\\x86\\x93 Zeile \\xe2\\x86\\x90\\xe2\\x86\\x92 Wert");
        default:     return TR5("INTRO reescanea  TAB pagina  esc salir", "ENTER re-scan  TAB page  esc back",
                                "INTRO reescanea  TAB pagina  esc salir", "ENTREE re-scan  TAB page  esc retour",
                                "ENTER erneut  TAB Seite  esc zuruck");
    }
}

static void draw(void)
{
    if (s_hint_page != s_page) {
        s_hint_page = s_page;
        nucleo_app_set_hint(caps_hint());
    }
    int top = nucleo_app_content_top(), h = nucleo_app_content_height();
    d.fillRect(0, top, W, h, BG);
    char rt[40];
    snprintf(rt, sizeof(rt), "%s %s", page_name(s_page), kind_label(s_info.kind));
    int y0 = app_ui_title(TR5("Caps EXT", "Caps EXT", "Caps EXT", "Caps EXT", "Caps EXT"), C_BLUE, rt);
    switch (s_page) {
        case CP_NFC: view_nfc_page(y0); break;
        case CP_SUB: view_sub(y0); break;
        default:     view_detect(y0); break;
    }
}

static bool poll(void)
{
    if (!app_ui_frame_due(&s_last_poll_us, 5)) return false;
    if (s_page == CP_NFC && s_info.kind == CAP_KIND_CC1101_NFC && s_info.nfc_ok) {
        int64_t now = esp_timer_get_time();
        if (now - s_last_scan_us > 2000000) {   // rescan every 2 s while the page is open
            do_nfc_scan();
            return true;
        }
        return false;
    }
    if (s_page == CP_SUB && s_sub_rx && s_sub_inited) {
        uint8_t buf[64];
        size_t n = 0;
        int rssi2 = 0, lqi = 0;
        bool crc = false;
        if (nucleo_cc1101_rx_poll(buf, sizeof(buf), &n, &rssi2, &lqi, &crc) == ESP_OK) {
            s_rx_rssi_x2 = rssi2; s_rx_lqi = lqi; s_rx_crc = crc; s_rx_have = true;
            int o = 0;
            for (size_t i = 0; i < n && o < (int)sizeof(s_rx_text) - 1; i++)
                s_rx_text[o++] = (buf[i] >= 32 && buf[i] < 127) ? (char)buf[i] : '.';
            s_rx_text[o] = 0;
            nucleo_app_request_draw();
            return true;
        }
    }
    return false;
}

static void tab(void)
{
    s_page = (s_page + 1) % CP_COUNT;
    if (s_page == CP_SUB && !s_sub_inited && s_info.kind == CAP_KIND_CC1101_NFC && s_info.cc1101_ok) {
        nucleo_cc1101_cfg_defaults(&s_sub_cfg);
        if (nucleo_cc1101_init(&s_sub_cfg) == ESP_OK) {
            nucleo_cc1101_cfg_get(&s_sub_cfg);
            s_sub_inited = true;
        }
    }
    s_last_poll_us = 0;
    nucleo_app_request_draw();
}

static bool back(int key)
{
    if (key == NK_LEFT && s_page == CP_SUB) { sub_row_adj(-1); return true; }
    return false;   // Esc falls through: framework closes the app
}

static void on_key(int key, char ch)
{
    if (key == NK_ENTER) {
        switch (s_page) {
            case CP_DETECT: scan_detect(); break;
            case CP_NFC:    do_nfc_scan(); break;
            case CP_SUB:    sub_tx_test(); break;
        }
        return;
    }
    if (s_page == CP_SUB) {
        if (key == NK_UP) { s_sub_row = (s_sub_row + 3) % 4; nucleo_app_request_draw(); return; }
        if (key == NK_DOWN) { s_sub_row = (s_sub_row + 1) % 4; nucleo_app_request_draw(); return; }
        if (key == NK_RIGHT) { sub_row_adj(+1); return; }
        if (ch == 'r' || ch == 'R') { sub_toggle_rx(); return; }
    }
}

static void enter(void)
{
    s_page = CP_DETECT;
    s_hint_page = -1;
    s_last_poll_us = 0;
    s_last_scan_us = 0;
    nucleo_app_set_hint(caps_hint());
    nucleo_app_set_tab_handler(tab);
    nucleo_app_set_back_handler(back);
    nucleo_app_set_poll_handler(poll);
    scan_detect();
}

static void on_exit(void)
{
    if (s_sub_rx) { nucleo_cc1101_idle(); s_sub_rx = false; }
    if (s_info.kind == CAP_KIND_CC1101_NFC) nucleo_nfc_field_off();
}

extern "C" void nucleo_register_caps(void)
{
    static const nucleo_app_def_t app = {
        "caps", "Caps EXT", "Tools", "Cap detectado: LoRa/GNSS o CC1101+NFC (control NFC/Sub-1GHz)",
        'C', C_BLUE, enter, on_key, nullptr, draw, on_exit, 0,
        nullptr, nullptr
    };
    nucleo_app_register(&app);
}
