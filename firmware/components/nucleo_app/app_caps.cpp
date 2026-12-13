// Caps EXT — control hub for the Cardputer ADV Cap modules. One page per module
// (DETECT / GNSS / LORA / NFC / SUB): full live information, every user-visible
// parameter editable with arrows, and actions on ENTER. TAB cycles pages,
// UP/DOWN moves between rows, LEFT/RIGHT adjust the selected parameter.
// Modifiable parameters persist where it matters: the LoRa modem config goes
// to settings.json "cap" (applied live via nucleo_lora_reconfigure), the GNSS
// CSV log toggles are runtime (boot default ON, 10 s).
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
#include "nucleo_prefs.h"
#include "nucleo_board.h"
#include "esp_timer.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "app_gfx.h"

enum { CP_DETECT, CP_GNSS, CP_LORA, CP_NFC, CP_SUB, CP_COUNT };
static int s_page;
static int s_row;
static nucleo_cap_info_t s_info;

// GNSS page state
static int s_gnss_mode_idx;              // 0 hot, 1 warm, 2 cold
static const int CSV_IVALS[6] = { 1, 5, 10, 30, 60, 300 };
static char s_gnss_status[48] = "";

// LoRa page state
static nucleo_lora_cfg_t s_lora_edit;
static int s_hub_beacon_s;
static int64_t s_hub_beacon_next_us;
static uint32_t s_hub_beacon_count;
static char s_lora_status[48] = "";

// NFC page state
static nucleo_nfc_tag_t s_tag;
static bool s_tag_ok;
static uint8_t s_blk0[16];
static bool s_blk0_ok;
static bool s_nfc_auto = true;
static bool s_nfc_wakeup;
static char s_nfc_status[48] = "";

// Sub-1GHz page state
static nucleo_cc1101_cfg_t s_sub_cfg;
static bool s_sub_inited;
static bool s_sub_failed;
static bool s_sub_rx;
static char s_sub_status[48] = "";
static char s_rx_text[48] = "";
static int s_rx_rssi_x2, s_rx_lqi;
static bool s_rx_crc, s_rx_have;
static uint32_t s_sub_txcount;

static int64_t s_last_poll_us;
static int64_t s_last_scan_us;
static int s_hint_page = -1;
static uint32_t s_last_key;
static bool s_key_set;

static const char *page_name(int p)
{
    switch (p) {
        case CP_GNSS: return "GNSS";
        case CP_LORA: return "LoRa";
        case CP_NFC:  return "NFC";
        case CP_SUB:  return "Sub-1GHz";
        default:      return TR5("Detectar", "Detect", "Detectar", "Detecter", "Erkennen");
    }
}
static const char *kind_label(nucleo_cap_kind_t k)
{
    switch (k) {
        case CAP_KIND_LORA_GNSS:  return "LoRa-1262";
        case CAP_KIND_CC1101_NFC: return "CC1101+NFC";
        case CAP_KIND_UNKNOWN:    return "UNKNOWN";
        default:                  return "NONE";
    }
}
static void fmt_coord(double v, bool lat, char *b, size_t n)
{
    double a = v < 0 ? -v : v;
    int deg = (int)a;
    double mins = (a - deg) * 60.0;
    char hemi = lat ? (v < 0 ? 'S' : 'N') : (v < 0 ? 'W' : 'E');
    snprintf(b, n, "%d\xc2\xb0%05.2f'%c", deg, mins, hemi);
}
static void info_line(int y, const char *label, const char *value, unsigned short col)
{
    d.setTextSize(1); d.setTextColor(MUTED, BG); d.setCursor(8, y); d.print(label);
    d.setTextColor(col, BG); d.setCursor(56, y); d.print(value);
}
static void row_line(int y, bool sel, const char *label, const char *value)
{
    d.setTextSize(1);
    if (sel) { d.setTextColor(0xFFFF, BG); d.setCursor(4, y); d.print(">"); }
    d.setTextColor(sel ? 0xFFFF : FG, BG); d.setCursor(14, y); d.print(label);
    d.setTextColor(sel ? 0xFFFF : MUTED, BG); d.setCursor(112, y); d.print(value);
}

// ---- DETECT page ---------------------------------------------------------------------------------
static void view_detect(int y0)
{
    char b[64];
    d.setTextSize(2); d.setTextColor(s_info.kind == CAP_KIND_NONE ? C_YELLOW : C_GREEN, BG);
    d.setCursor(8, y0 + 2); d.print(kind_label(s_info.kind));
    d.setTextSize(1);
    int y = y0 + 24;
    auto ev = [&](const char *label, const char *value, bool good) {
        d.setTextColor(MUTED, BG); d.setCursor(8, y); d.print(label);
        d.setTextColor(good ? C_GREEN : FG, BG); d.setCursor(100, y); d.print(value);
        y += 11;
    };
    ev("PI4IOE 0x43", s_info.pi4ioe_ack ? "ACK" : "-", s_info.pi4ioe_ack);
    {
        nucleo_gps_state_t gs;
        bool gseen = nucleo_gps_get(&gs);
        snprintf(b, sizeof(b), "%s", gseen ? (gs.fix ? "fix" : "rx") : "-");
        ev("GNSS", b, gseen && gs.fix);
    }
    ev("SX1262", s_info.sx1262_ok ? "presente" : "-", s_info.sx1262_ok);
    snprintf(b, sizeof(b), "%s", s_info.cc1101_ok ? "v0x14 OK" : "-");
    ev("CC1101", b, s_info.cc1101_ok);
    snprintf(b, sizeof(b), "%s", s_info.nfc_ok ? "tipo 5 OK" : "-");
    ev("ST25R3916", b, s_info.nfc_ok);
    d.setTextColor(MUTED, BG); d.setCursor(8, y + 2);
    d.print(TR5("INTRO reescanea - monta el Cap con el equipo apagado",
                "ENTER re-scan - fit the cap powered off",
                "INTRO reescanea - monta el Cap con el equipo apagado",
                "ENTREE re-scan - Cap monte hors tension",
                "ENTER erneut - Cap ausgeschaltet montieren"));
}

// ---- GNSS page -----------------------------------------------------------------------------------
static void gnss_csv_path(const nucleo_gps_state_t *st, char *out, size_t n)
{
    if (st->fix && st->year >= 2024)
        snprintf(out, n, NUCLEO_SD_MOUNT "/data/gps/satlog-%04d%02d%02d.csv", st->year, st->month, st->day);
    else
        snprintf(out, n, NUCLEO_SD_MOUNT "/data/gps/satlog-boot.csv");
}
static void view_gnss(int y0)
{
    nucleo_gps_state_t st;
    bool seen = nucleo_gps_get(&st);
    nucleo_gps_csv_status_t cs;
    nucleo_gps_csv_status(&cs);
    char b[64], b2[32];
    d.setTextSize(1);
    if (!seen) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 2);
        d.print(TR5("Sin modulo GNSS / sin tramas", "No GNSS module / no sentences",
                    "Sin modulo GNSS / sin tramas", "Aucun module GNSS", "Kein GNSS-Modul"));
    } else {
        snprintf(b, sizeof(b), "%s", st.fix ? "FIX" : "RX (sin fix)");
        info_line(y0 + 2, "ESTADO", b, st.fix ? C_GREEN : C_YELLOW);
        if (st.fix) {
            char la[28], lo[28];
            fmt_coord(st.lat_deg, true, la, sizeof(la));
            fmt_coord(st.lon_deg, false, lo, sizeof(lo));
            snprintf(b, sizeof(b), "%s %s", la, lo);
            info_line(y0 + 11, "POS", b, FG);
            snprintf(b, sizeof(b), "alt %.0f m  vel %.1f km/h", (double)st.alt_m, (double)st.speed_kmh);
            info_line(y0 + 20, "", b, FG);
            snprintf(b, sizeof(b), "sats %d/%d  HDOP %.1f", st.sats_used, st.sats_view, (double)st.hdop);
            info_line(y0 + 29, "", b, FG);
            snprintf(b, sizeof(b), "%02d:%02d:%02dZ tramas %lu", st.hour, st.min, st.sec, (unsigned long)st.sentences);
            info_line(y0 + 38, "", b, MUTED);
        } else {
            snprintf(b, sizeof(b), "sats vista %d", st.sats_view);
            info_line(y0 + 11, "", b, FG);
        }
    }
    (void)b2;
    // parameter/action rows
    int ry = y0 + 50;
    row_line(ry, s_row == 0, "CSV log", cs.enabled ? "ON" : "OFF"); ry += 10;
    snprintf(b, sizeof(b), "%d s", cs.interval_s);
    row_line(ry, s_row == 1, TR5("Intervalo CSV", "CSV interval", "Intervalo CSV", "Intervalle CSV", "CSV-Intervall"), b); ry += 10;
    row_line(ry, s_row == 2, TR5("Reinicio GNSS", "GNSS restart", "Reinicio GNSS", "Reinit. GNSS", "GNSS-Neustart"),
             s_gnss_mode_idx == 0 ? "hot" : s_gnss_mode_idx == 1 ? "warm" : "cold"); ry += 10;
    row_line(ry, s_row == 3, TR5("Borrar CSV hoy", "Delete today's CSV", "Borrar CSV hoy", "Suppr. CSV du jour", "CSV heute loschen"), "ENTER"); ry += 10;
    if (s_gnss_status[0]) {
        d.setTextColor(C_GREEN, BG); d.setCursor(8, ry + 2); d.print(s_gnss_status);
    }
}

// ---- LoRa page -----------------------------------------------------------------------------------
static void lora_send_position_status(void)
{
    nucleo_gps_state_t st;
    char pkt[96];
    if (nucleo_gps_get(&st) && st.fix)
        snprintf(pkt, sizeof(pkt), "NUCLEOOS GPS %.7f,%.7f alt%.0fm sats%d", st.lat_deg, st.lon_deg,
                 (double)st.alt_m, st.sats_used);
    else
        snprintf(pkt, sizeof(pkt), "NUCLEOOS GPS no-fix sats%d", st.sats_view);
    esp_err_t e = nucleo_lora_send((const uint8_t *)pkt, strlen(pkt));
    snprintf(s_lora_status, sizeof(s_lora_status), "%s (%d B)", e == ESP_OK ? "TX OK" : "TX FAIL", (int)strlen(pkt));
}
static void lora_apply_save(void)
{
    esp_err_t e = nucleo_lora_reconfigure(&s_lora_edit);
    if (e == ESP_OK) {
        bool g = true; float f; int pw, sf, bw, cr, sy, pre;
        nucleo_lora_cfg_t cur;
        nucleo_lora_cfg_get(&cur);
        nucleo_prefs_load_cap(&g, &f, &pw, &sf, &bw, &cr, &sy, &pre);
        nucleo_prefs_save_cap(g, cur.freq_mhz, cur.power_dbm, cur.sf, cur.bw_khz, cur.cr, cur.sync_word, cur.preamble);
        snprintf(s_lora_status, sizeof(s_lora_status), "%s", "GUARDADO");
    } else {
        snprintf(s_lora_status, sizeof(s_lora_status), "ERROR %d", (int)e);
    }
    nucleo_app_request_draw();
}
static void lora_cfg_from_prefs(nucleo_lora_cfg_t *out)
{
    nucleo_lora_cfg_defaults(out);
    bool g = true; float f; int pw, sf, bw, cr, sy, pre;
    nucleo_prefs_load_cap(&g, &f, &pw, &sf, &bw, &cr, &sy, &pre);
    out->freq_mhz = f; out->power_dbm = pw; out->sf = sf;
    out->bw_khz = bw; out->cr = cr; out->sync_word = sy; out->preamble = pre;
}

static void view_lora_page(int y0)
{
    d.setTextSize(1);
    if (!nucleo_lora_present()) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 2);
        d.print(TR5("SX1262 non rilevato - Cap LoRa-1262 montata?",
                    "SX1262 not detected - is the Cap LoRa-1262 fitted?",
                    "SX1262 no detectado: monta la Cap LoRa-1262",
                    "SX1262 non detecte", "SX1262 nicht erkannt"));
        if (s_info.pi4ioe_ack) {
            d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 14);
            d.print(TR5("(PI4IOE presente: reinizializzazione in corso...)",
                        "(PI4IOE present: retrying init...)",
                        "(PI4IOE presente: reintentando init...)",
                        "(PI4IOE present: reinit...)", "(PI4IOE vorhanden: Reinit...)"));
        }
        return;
    }
    char b[72];
    snprintf(b, sizeof(b), "TX %lu RX %lu  ult %d dBm", (unsigned long)nucleo_lora_tx_count(),
             (unsigned long)nucleo_lora_rx_count(), nucleo_lora_last_rssi_dbm());
    d.setTextColor(FG, BG); d.setCursor(8, y0 + 2); d.print(b);
    static const char *LBL[7] = { "Frec.", "SF", "BW", "CR", "Pot.", "Sync", "Preamb." };
    int ry = y0 + 16;
    for (int i = 0; i < 7; i++) {
        char vb[24];
        switch (i) {
            case 0: snprintf(vb, sizeof(vb), "%.1f MHz", (double)s_lora_edit.freq_mhz); break;
            case 1: snprintf(vb, sizeof(vb), "SF%d", s_lora_edit.sf); break;
            case 2: snprintf(vb, sizeof(vb), "%d kHz", s_lora_edit.bw_khz); break;
            case 3: snprintf(vb, sizeof(vb), "4/%d", s_lora_edit.cr); break;
            case 4: snprintf(vb, sizeof(vb), "%+d dBm", s_lora_edit.power_dbm); break;
            case 5: snprintf(vb, sizeof(vb), "0x%02x %s", s_lora_edit.sync_word,
                             s_lora_edit.sync_word == 0x34 ? "public" : s_lora_edit.sync_word == 0x12 ? "private" : ""); break;
            default: snprintf(vb, sizeof(vb), "%d simb", s_lora_edit.preamble); break;
        }
        row_line(ry, s_row == i, LBL[i], vb);
        ry += 9;
    }
    row_line(ry, s_row == 7, TR5("Enviar posicion", "Send position", "Enviar posicion", "Envoi position", "Position senden"), "ENTER"); ry += 9;
    if (s_hub_beacon_s > 0) {
        int64_t rem = (s_hub_beacon_next_us - esp_timer_get_time()) / 1000000;
        if (rem < 0) rem = 0;
        snprintf(b, sizeof(b), "%ds #%lu -%llds", s_hub_beacon_s, (unsigned long)s_hub_beacon_count, (long long)rem);
        row_line(ry, s_row == 8, "Beacon", b);
    } else {
        row_line(ry, s_row == 8, "Beacon", "OFF");
    }
    ry += 9;
    if (s_lora_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(8, ry); d.print(s_lora_status); }
}

// ---- NFC page ------------------------------------------------------------------------------------
static const char *tag_type_guess(const nucleo_nfc_tag_t *t)
{
    if (t->sak == 0x08) return "MIFARE Classic 1K";
    if (t->sak == 0x18) return "MIFARE Classic 4K";
    if (t->sak == 0x00 && t->atqa == 0x0044) return "Ultralight/NTAG";
    if (t->sak == 0x20) return "ISO14443-4/DESFire?";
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
    if (!nucleo_nfc_field_on()) nucleo_nfc_set_field(true);
    nucleo_nfc_tag_t tag;
    esp_err_t e = nucleo_nfc_poll_tag(&tag, s_nfc_wakeup);
    s_blk0_ok = false;
    if (e == ESP_OK) {
        s_tag = tag;
        s_tag_ok = true;
        snprintf(s_nfc_status, sizeof(s_nfc_status), "%s", tag.collision ? "COLLISION" : "OK");
        if ((tag.sak & 0x08) && tag.uid_len >= 4) {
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
static void view_nfc_page(int y0)
{
    d.setTextSize(1);
    if (s_info.kind != CAP_KIND_CC1101_NFC || !s_info.nfc_ok) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 2);
        d.print(TR5("Cap NFC no detectado - monta el Cap CC1101 & NFC",
                    "NFC cap not detected - fit the Cap CC1101 & NFC",
                    "Cap NFC no detectado: monta la Cap CC1101 y NFC",
                    "Cap NFC non detecte", "NFC-Cap nicht erkannt"));
        return;
    }
    char b[72];
    snprintf(b, sizeof(b), "ST25R3916 tipo %u rev %u", s_info.nfc_type, s_info.nfc_rev);
    d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 2); d.print(b);
    if (!s_tag_ok) {
        d.setTextColor(FG, BG); d.setCursor(8, y0 + 16);
        d.print(TR5("Acerca una tarjeta NFC-A...", "Hold an NFC-A card near the cap...",
                    "Acerca una tarjeta NFC-A...", "Approchez une carte NFC-A...", "NFC-A-Karte anhalten..."));
        if (s_nfc_status[0]) { d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 27); d.print(s_nfc_status); }
    } else {
        int o = snprintf(b, sizeof(b), "UID ");
        for (int i = 0; i < s_tag.uid_len; i++) o += snprintf(b + o, sizeof(b) - o, "%02X%s", s_tag.uid[i], i + 1 < s_tag.uid_len ? " " : "");
        d.setTextColor(0xFFFF, BG); d.setCursor(8, y0 + 14); d.print(b);
        snprintf(b, sizeof(b), "%s ATQA %04X SAK %02X", tag_type_guess(&s_tag), s_tag.atqa, s_tag.sak);
        d.setTextColor(FG, BG); d.setCursor(8, y0 + 25); d.print(b);
        if (s_tag.collision) {
            d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 36); d.print("COLLISION - una sola tarjeta");
        }
        if (s_blk0_ok) {
            int ho = snprintf(b, sizeof(b), "B0 ");
            for (int i = 0; i < 16; i++) ho += snprintf(b + ho, sizeof(b) - ho, "%02X", s_blk0[i]);
            d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 46); d.print(b);
            int po = snprintf(b, sizeof(b), "   ");
            for (int i = 0; i < 16; i++) po += snprintf(b + po, sizeof(b) - po, "%c", (s_blk0[i] >= 32 && s_blk0[i] < 127) ? s_blk0[i] : '.');
            d.setCursor(8, y0 + 56); d.print(b);
        } else if (s_tag.sak & 0x08) {
            d.setTextColor(MUTED, BG); d.setCursor(8, y0 + 46); d.print("MIFARE: sin llave por defecto");
        }
    }
    int ry = y0 + 62;
    row_line(ry, s_row == 0, "Campo RF", nucleo_nfc_field_on() ? "ON" : "OFF"); ry += 9;
    row_line(ry, s_row == 1, "Auto-scan", s_nfc_auto ? "ON" : "OFF"); ry += 9;
    row_line(ry, s_row == 2, TR5("Modo", "Mode", "Modo", "Mode", "Modus"), s_nfc_wakeup ? "WUPA" : "REQA"); ry += 9;
    row_line(ry, s_row == 3, TR5("Escanear ahora", "Scan now", "Escanear ahora", "Scanner", "Jetzt scannen"), "ENTER"); ry += 9;
    if (s_nfc_status[0] && s_tag_ok) { d.setTextColor(C_GREEN, BG); d.setCursor(8, ry); d.print(s_nfc_status); }
}

// ---- Sub-1GHz page --------------------------------------------------------------------------------
static void view_sub(int y0)
{
    d.setTextSize(1);
    if (s_info.kind != CAP_KIND_CC1101_NFC || !s_info.cc1101_ok) {
        d.setTextColor(C_YELLOW, BG); d.setCursor(8, y0 + 2);
        d.print(TR5("Cap CC1101 no detectado - monta el Cap CC1101 & NFC",
                    "CC1101 cap not detected - fit the Cap CC1101 & NFC",
                    "Cap CC1101 no detectado: monta la Cap CC1101 y NFC",
                    "Cap CC1101 non detecte", "CC1101-Cap nicht erkannt"));
        return;
    }
    if (!s_sub_inited) {
        d.setTextColor(s_sub_failed ? C_RED : MUTED, BG); d.setCursor(8, y0 + 2);
        d.print(s_sub_failed ? "CC1101 init FAIL (INTRO reintentar)" : "CC1101 init...");
        return;
    }
    char b[72];
    snprintf(b, sizeof(b), "TX %lu RX %lu", (unsigned long)nucleo_cc1101_tx_count(), (unsigned long)nucleo_cc1101_rx_count());
    d.setTextColor(FG, BG); d.setCursor(8, y0 + 2); d.print(b);
    if (s_sub_status[0]) { d.setTextColor(C_GREEN, BG); d.setCursor(120, y0 + 2); d.print(s_sub_status); }
    static const char *LBL[7] = { "Freq", "Baud", "Desv.", "BW RX", "Pot.", "Mod", "Preamb." };
    int ry = y0 + 14;
    for (int i = 0; i < 7; i++) {
        char vb[24];
        switch (i) {
            case 0: snprintf(vb, sizeof(vb), "%.1f MHz", (double)s_sub_cfg.freq_mhz); break;
            case 1: snprintf(vb, sizeof(vb), "%d bps", s_sub_cfg.baud); break;
            case 2: snprintf(vb, sizeof(vb), "%d Hz", s_sub_cfg.deviation_hz); break;
            case 3: snprintf(vb, sizeof(vb), "%d kHz", s_sub_cfg.rx_bw_hz / 1000); break;
            case 4: snprintf(vb, sizeof(vb), "%+d dBm", s_sub_cfg.power_dbm); break;
            case 5: snprintf(vb, sizeof(vb), "%s", s_sub_cfg.modulation ? "GFSK" : "2-FSK"); break;
            default: snprintf(vb, sizeof(vb), "%d bits", s_sub_cfg.preamble_bits); break;
        }
        row_line(ry, s_row == i, LBL[i], vb);
        ry += 8;
    }
    row_line(ry, s_row == 7, "TX test", "ENTER"); ry += 8;
    row_line(ry, s_row == 8, "RX escucha", s_sub_rx ? "ON" : "OFF"); ry += 8;
    if (s_rx_have) {
        char rb[72];
        snprintf(rb, sizeof(rb), "RX %+.1f dBm LQI%d %s", s_rx_rssi_x2 / 2.0, s_rx_lqi, s_rx_crc ? "CRCok" : "CRC!");
        d.setTextColor(FG, BG); d.setCursor(8, ry + 1); d.print(rb);
        d.setTextColor(MUTED, BG); d.setCursor(8, ry + 10);
        d.print(s_rx_text);
    } else if (s_sub_rx) {
        d.setTextColor(MUTED, BG); d.setCursor(8, ry + 1); d.print("RX escuchando...");
    }
}

// ---- plumbing -------------------------------------------------------------------------------------
static const char *caps_hint(void)
{
    switch (s_page) {
        case CP_GNSS: return TR5("arriba/abajo fila  izq/der valor  INTRO accion",
                                 "up/down row  left/right value  ENTER action",
                                 "arriba/abajo fila  izq/der valor  INTRO accion",
                                 "haut/bas ligne  gauche/droite valeur  ENTREE action",
                                 "oben/unten Zeile  links/rechts Wert  ENTER Aktion");
        case CP_LORA: return TR5("arriba/abajo fila  izq/der valor  INTRO guardar/enviar",
                                 "up/down row  left/right value  ENTER save/send",
                                 "arriba/abajo fila  izq/der valor  INTRO guardar/enviar",
                                 "haut/bas ligne  gauche/droite valeur  ENTREE sauver",
                                 "oben/unten Zeile  links/rechts Wert  ENTER speichern");
        case CP_NFC:  return TR5("INTRO escanear  arriba/abajo fila  izq/der opcion",
                                 "ENTER scan  up/down row  left/right option",
                                 "INTRO escanear  arriba/abajo fila  izq/der opcion",
                                 "ENTREE scan  haut/bas ligne  gauche/droite option",
                                 "ENTER scannen  oben/unten Zeile  links/rechts Option");
        case CP_SUB:  return TR5("arriba/abajo fila  izq/der valor  INTRO TX/RX",
                                 "up/down row  left/right value  ENTER TX/RX",
                                 "arriba/abajo fila  izq/der valor  INTRO TX/RX",
                                 "haut/bas ligne  gauche/droite valeur  ENTREE TX/RX",
                                 "oben/unten Zeile  links/rechts Wert  ENTER TX/RX");
        default:      return TR5("INTRO reescanea  TAB pagina  esc salir",
                                 "ENTER re-scan  TAB page  esc back",
                                 "INTRO reescanea  TAB pagina  esc salir",
                                 "ENTREE re-scan  TAB page  esc retour",
                                 "ENTER erneut scannen  TAB Seite  esc zuruck");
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
    char rt[48];
    snprintf(rt, sizeof(rt), "%s %s", page_name(s_page), kind_label(s_info.kind));
    int y0 = app_ui_title(TR5("Caps EXT", "Caps EXT", "Caps EXT", "Caps EXT", "Caps EXT"), C_BLUE, rt);
    switch (s_page) {
        case CP_GNSS: view_gnss(y0); break;
        case CP_LORA: view_lora_page(y0); break;
        case CP_NFC:  view_nfc_page(y0); break;
        case CP_SUB:  view_sub(y0); break;
        default:      view_detect(y0); break;
    }
}

static uint32_t page_key(void)
{
    uint32_t h = 2166136261u;
    auto mix = [&](uint32_t v) { h ^= v * 16777619u; };
    mix((uint32_t)s_page);
    mix((uint32_t)s_row);
    switch (s_page) {
        case CP_GNSS: {
            nucleo_gps_state_t st;
            bool seen = nucleo_gps_get(&st);
            nucleo_gps_csv_status_t cs;
            nucleo_gps_csv_status(&cs);
            mix(seen ? 1u : 0u); mix(st.fix ? 1u : 0u);
            mix((uint32_t)llround(st.lat_deg * 5400.0));
            mix((uint32_t)llround(st.lon_deg * 5400.0));
            mix((uint32_t)llround(st.alt_m));
            mix((uint32_t)st.sats_used); mix((uint32_t)st.sats_view);
            mix(cs.rows); mix(cs.enabled ? 1u : 0u); mix((uint32_t)cs.interval_s);
            mix((uint32_t)s_gnss_mode_idx);
            for (const char *s = s_gnss_status; *s; s++) mix((uint8_t)*s);
            break;
        }
        case CP_LORA: {
            mix(nucleo_lora_tx_count()); mix(nucleo_lora_rx_count());
            mix((uint32_t)(nucleo_lora_last_rssi_dbm() + 200));
            mix((uint32_t)s_hub_beacon_s); mix(s_hub_beacon_count);
            if (s_hub_beacon_s > 0) {
                int64_t rem = (s_hub_beacon_next_us - esp_timer_get_time()) / 2000000;
                mix((uint32_t)(rem > 0 ? rem : 0));
            }
            mix((uint32_t)(s_lora_edit.freq_mhz * 10.0f + 0.5f));
            mix((uint32_t)s_lora_edit.sf); mix((uint32_t)s_lora_edit.bw_khz);
            mix((uint32_t)s_lora_edit.cr); mix((uint32_t)(s_lora_edit.power_dbm + 32));
            mix((uint32_t)s_lora_edit.sync_word); mix((uint32_t)s_lora_edit.preamble);
            for (const char *s = s_lora_status; *s; s++) mix((uint8_t)*s);
            break;
        }
        case CP_NFC:
            mix(s_tag_ok ? 1u : 0u); mix(s_blk0_ok ? 1u : 0u);
            mix(s_nfc_auto ? 1u : 0u); mix(s_nfc_wakeup ? 1u : 0u);
            mix(nucleo_nfc_field_on() ? 1u : 0u);
            if (s_tag_ok) for (int i = 0; i < s_tag.uid_len; i++) mix(s_tag.uid[i]);
            for (const char *s = s_nfc_status; *s; s++) mix((uint8_t)*s);
            break;
        case CP_SUB:
            mix(nucleo_cc1101_tx_count()); mix(nucleo_cc1101_rx_count());
            mix(s_sub_rx ? 1u : 0u); mix(s_rx_have ? 1u : 0u);
            mix((uint32_t)(s_sub_cfg.freq_mhz * 10.0f + 0.5f));
            mix((uint32_t)s_sub_cfg.baud); mix((uint32_t)s_sub_cfg.deviation_hz);
            mix((uint32_t)s_sub_cfg.rx_bw_hz); mix((uint32_t)(s_sub_cfg.power_dbm + 32));
            mix((uint32_t)s_sub_cfg.modulation); mix((uint32_t)s_sub_cfg.preamble_bits);
            for (const char *s = s_rx_text; *s; s++) mix((uint8_t)*s);
            break;
        default:
            mix((uint32_t)s_info.kind);
            break;
    }
    return h;
}

static bool poll(void)
{
    if (!app_ui_frame_due(&s_last_poll_us, 5)) return false;
    // Self-heal: if the LoRa-1262 cap is evidenced (PI4IOE ACK) but a driver failed
    // to come up at boot (or the cap was swapped warm), retry init here, throttled.
    if (s_info.pi4ioe_ack && (s_page == CP_LORA || s_page == CP_GNSS)) {
        static int64_t s_heal_try_us;
        int64_t now = esp_timer_get_time();
        if (now - s_heal_try_us > 3000000) {
            s_heal_try_us = now;
            bool healed = false;
            if (s_page == CP_LORA && !nucleo_lora_present()) {
                nucleo_lora_cfg_t lc;
                lora_cfg_from_prefs(&lc);
                if (nucleo_lora_init(&lc, nucleo_kbd_i2c_bus()) == ESP_OK) {
                    nucleo_lora_cfg_get(&s_lora_edit);
                    healed = true;
                }
            }
            if (s_page == CP_GNSS) {
                nucleo_gps_state_t gs;
                if (!nucleo_gps_get(&gs) && nucleo_gps_init() == ESP_OK) healed = true;
            }
            if (healed) {
                nucleo_cap_detect(nucleo_kbd_i2c_bus(), &s_info);   // refresh evidence rows
                nucleo_app_request_draw();
                return true;
            }
        }
    }
    if (s_page == CP_NFC && s_info.kind == CAP_KIND_CC1101_NFC && s_info.nfc_ok && s_nfc_auto && nucleo_nfc_field_on()) {
        int64_t now = esp_timer_get_time();
        if (now - s_last_scan_us > 2000000) {
            do_nfc_scan();
            return true;
        }
    }
    if (s_page == CP_LORA && s_hub_beacon_s > 0 && nucleo_lora_present()) {
        int64_t now = esp_timer_get_time();
        if (now >= s_hub_beacon_next_us) {
            lora_send_position_status();
            s_hub_beacon_count++;
            s_hub_beacon_next_us = now + (int64_t)s_hub_beacon_s * 1000000;
            nucleo_app_request_draw();
            return true;
        }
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
    uint32_t k = page_key();
    if (s_key_set && k == s_last_key) return false;
    s_last_key = k;
    s_key_set = true;
    return true;
}

static void tab(void)
{
    s_page = (s_page + 1) % CP_COUNT;
    s_row = 0;
    s_key_set = false;
    if (s_page == CP_LORA) nucleo_lora_cfg_get(&s_lora_edit);
    if (s_page == CP_SUB && !s_sub_inited && s_info.kind == CAP_KIND_CC1101_NFC && s_info.cc1101_ok) {
        nucleo_cc1101_cfg_defaults(&s_sub_cfg);
        if (nucleo_cc1101_init(&s_sub_cfg) == ESP_OK) {
            nucleo_cc1101_cfg_get(&s_sub_cfg);
            s_sub_inited = true;
        } else s_sub_failed = true;
    }
    s_last_poll_us = 0;
    nucleo_app_request_draw();
}

static int page_rows(void)
{
    switch (s_page) {
        case CP_GNSS: return 4;
        case CP_LORA: return 9;
        case CP_NFC:  return 4;
        case CP_SUB:  return 9;
        default:      return 0;
    }
}

// ---- parameter adjustment (shared by LEFT/RIGHT/ENTER-toggle) -----------------------------------
static void gnss_csv_cycle_interval(int dir)
{
    nucleo_gps_csv_status_t cs;
    nucleo_gps_csv_status(&cs);
    int idx = 2;
    for (int i = 0; i < 6; i++) if (CSV_IVALS[i] == cs.interval_s) idx = i;
    int nx = CSV_IVALS[(idx + dir + 6) % 6];
    nucleo_gps_csv_set(cs.enabled, nx);
}
static void adj_row(int dir)
{
    switch (s_page) {
        case CP_GNSS: {
            nucleo_gps_csv_status_t cs;
            nucleo_gps_csv_status(&cs);
            if (s_row == 0) nucleo_gps_csv_set(!cs.enabled, 0);
            else if (s_row == 1) gnss_csv_cycle_interval(dir);
            else if (s_row == 2) s_gnss_mode_idx = (s_gnss_mode_idx + dir + 3) % 3;
            break;
        }
        case CP_LORA: {
            nucleo_lora_cfg_t *c = &s_lora_edit;
            switch (s_row) {
                case 0:
                    c->freq_mhz += dir * 0.1f;
                    if (c->freq_mhz < 860.0f) c->freq_mhz = 860.0f;
                    if (c->freq_mhz > 930.0f) c->freq_mhz = 930.0f;
                    c->freq_mhz = roundf(c->freq_mhz * 10.0f) / 10.0f;
                    break;
                case 1: c->sf += dir; if (c->sf < 7) c->sf = 7; if (c->sf > 12) c->sf = 12; break;
                case 2: {
                    static const int BWL[3] = { 125, 250, 500 };
                    int idx = 0;
                    for (int i = 0; i < 3; i++) if (BWL[i] == c->bw_khz) idx = i;
                    c->bw_khz = BWL[(idx + dir + 3) % 3];
                    break;
                }
                case 3: c->cr += dir; if (c->cr < 5) c->cr = 5; if (c->cr > 8) c->cr = 8; break;
                case 4: c->power_dbm += dir; if (c->power_dbm < -9) c->power_dbm = -9; if (c->power_dbm > 22) c->power_dbm = 22; break;
                case 5: c->sync_word = (c->sync_word == 0x34) ? 0x12 : 0x34; break;
                case 6: {
                    static const int PREL[6] = { 8, 12, 16, 24, 32, 48 };
                    int idx = 2;
                    for (int i = 0; i < 6; i++) if (PREL[i] == c->preamble) idx = i;
                    c->preamble = PREL[(idx + dir + 6) % 6];
                    break;
                }
                case 8: {   // beacon interval cycle
                    static const int BI[4] = { 0, 10, 30, 60 };
                    int idx = 0;
                    for (int i = 0; i < 4; i++) if (BI[i] == s_hub_beacon_s) idx = i;
                    s_hub_beacon_s = BI[(idx + dir + 4) % 4];
                    if (s_hub_beacon_s > 0) s_hub_beacon_next_us = esp_timer_get_time() + (int64_t)s_hub_beacon_s * 1000000;
                    break;
                }
                default: break;
            }
            break;
        }
        case CP_NFC:
            if (s_row == 0) nucleo_nfc_set_field(!nucleo_nfc_field_on());
            else if (s_row == 1) s_nfc_auto = !s_nfc_auto;
            else if (s_row == 2) s_nfc_wakeup = !s_nfc_wakeup;
            break;
        case CP_SUB: {
            if (!s_sub_inited) break;
            switch (s_row) {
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
                    static const int DEVS[9] = { 1590, 4760, 9530, 19040, 25400, 38100, 76200, 190500, 380800 };
                    int idx = 4;
                    for (int i = 0; i < 9; i++) if (DEVS[i] == s_sub_cfg.deviation_hz) idx = i;
                    int nx = DEVS[(idx + dir + 9) % 9];
                    if (nucleo_cc1101_set_deviation(nx) == ESP_OK) s_sub_cfg.deviation_hz = nx;
                    break;
                }
                case 3: {
                    static const int BWS[10] = { 58000, 101000, 162000, 217000, 250000, 333000, 406000, 548000, 650000, 812000 };
                    int idx = 0;
                    for (int i = 0; i < 10; i++) if (BWS[i] == s_sub_cfg.rx_bw_hz) idx = i;
                    int nx = BWS[(idx + dir + 10) % 10];
                    if (nucleo_cc1101_set_rx_bw(nx) == ESP_OK) s_sub_cfg.rx_bw_hz = nx;
                    break;
                }
                case 4: {
                    static const int PWRS[8] = { -30, -20, -15, -10, 0, 5, 7, 10 };
                    int idx = 7;
                    for (int i = 0; i < 8; i++) if (PWRS[i] == s_sub_cfg.power_dbm) idx = i;
                    int nx = PWRS[(idx + dir + 8) % 8];
                    if (nucleo_cc1101_set_power(nx) == ESP_OK) s_sub_cfg.power_dbm = nx;
                    break;
                }
                case 5: {
                    int nx = s_sub_cfg.modulation ? 0 : 1;
                    if (nucleo_cc1101_set_modulation(nx) == ESP_OK) s_sub_cfg.modulation = nx;
                    break;
                }
                case 6: {
                    static const int PRES[8] = { 16, 24, 32, 48, 64, 96, 128, 192 };
                    int idx = 0;
                    for (int i = 0; i < 8; i++) if (PRES[i] == s_sub_cfg.preamble_bits) idx = i;
                    int nx = PRES[(idx + dir + 8) % 8];
                    if (nucleo_cc1101_set_preamble(nx) == ESP_OK) s_sub_cfg.preamble_bits = nx;
                    break;
                }
                case 8: {   // RX toggle row
                    s_sub_rx = !s_sub_rx;
                    if (s_sub_rx) nucleo_cc1101_rx_start();
                    else nucleo_cc1101_idle();
                    break;
                }
                default: break;
            }
            break;
        }
        default: break;
    }
    s_last_poll_us = 0;
    nucleo_app_request_draw();
}

static void do_enter(void)
{
    switch (s_page) {
        case CP_DETECT:
            nucleo_cap_detect(nucleo_kbd_i2c_bus(), &s_info);
            nucleo_app_request_draw();
            break;
        case CP_GNSS: {
            nucleo_gps_state_t st;
            nucleo_gps_get(&st);
            nucleo_gps_csv_status_t cs;
            nucleo_gps_csv_status(&cs);
            if (s_row == 0) {
                nucleo_gps_csv_set(!cs.enabled, 0);
                snprintf(s_gnss_status, sizeof(s_gnss_status), "CSV %s", cs.enabled ? "OFF" : "ON");
            } else if (s_row == 1) {
                gnss_csv_cycle_interval(+1);
                nucleo_gps_csv_status(&cs);
                snprintf(s_gnss_status, sizeof(s_gnss_status), "intervalo %d s", cs.interval_s);
            } else if (s_row == 2) {
                static const int MODES[3] = { 0, 1, 3 };
                static const char *MNAMES[3] = { "hot", "warm", "cold" };
                esp_err_t e = nucleo_gps_restart(MODES[s_gnss_mode_idx]);
                snprintf(s_gnss_status, sizeof(s_gnss_status), "reinicio %s %s", MNAMES[s_gnss_mode_idx],
                         e == ESP_OK ? "enviado" : "ERROR");
            } else if (s_row == 3) {
                char path[80];
                gnss_csv_path(&st, path, sizeof(path));
                snprintf(s_gnss_status, sizeof(s_gnss_status), "%s", remove(path) == 0 ? "CSV hoy borrado" : "sin archivo hoy");
            }
            nucleo_app_request_draw();
            break;
        }
        case CP_LORA:
            if (s_row == 0) {   // frequency presets
                static const float PRE[3] = { 868.1f, 915.0f, 923.2f };
                float nx = PRE[0];
                for (int i = 0; i < 3; i++) if (PRE[i] > s_lora_edit.freq_mhz + 0.05f) { nx = PRE[i]; break; }
                s_lora_edit.freq_mhz = nx;
                nucleo_app_request_draw();
            } else if (s_row == 7) {
                lora_send_position_status();
                nucleo_app_request_draw();
            } else if (s_row == 8) {
                adj_row(+1);
            } else {
                lora_apply_save();
            }
            break;
        case CP_NFC:
            if (s_row == 3) do_nfc_scan();
            else adj_row(+1);
            break;
        case CP_SUB:
            if (!s_sub_inited) {   // retry init after a failed first attempt
                nucleo_cc1101_cfg_defaults(&s_sub_cfg);
                if (nucleo_cc1101_init(&s_sub_cfg) == ESP_OK) {
                    nucleo_cc1101_cfg_get(&s_sub_cfg);
                    s_sub_inited = true; s_sub_failed = false;
                }
                nucleo_app_request_draw();
                break;
            }
            if (s_row == 0) {   // band presets
                static const float PRE[4] = { 315.0f, 433.92f, 868.1f, 915.0f };
                float nx = PRE[0];
                for (int i = 0; i < 4; i++) if (PRE[i] > s_sub_cfg.freq_mhz + 0.05f) { nx = PRE[i]; break; }
                if (s_sub_inited && nucleo_cc1101_set_freq(nx) == ESP_OK) s_sub_cfg.freq_mhz = nx;
                nucleo_app_request_draw();
            } else if (s_row == 7) {
                if (s_sub_inited) {
                    nucleo_cc1101_idle();
                    char pkt[48];
                    snprintf(pkt, sizeof(pkt), "NUCLEOOS SUB1G #%lu %.1fMHz", (unsigned long)s_sub_txcount, (double)s_sub_cfg.freq_mhz);
                    esp_err_t e = nucleo_cc1101_tx((const uint8_t *)pkt, strlen(pkt));
                    if (e == ESP_OK) s_sub_txcount++;
                    snprintf(s_sub_status, sizeof(s_sub_status), "%s (%d B)", e == ESP_OK ? "TX OK" : "TX FAIL", (int)strlen(pkt));
                }
                nucleo_app_request_draw();
            } else if (s_row == 8) {
                adj_row(+1);   // RX toggle is the adjust action of this row
            }
            break;
        default: break;
    }
    s_last_poll_us = 0;
}

static bool back(int key)
{
    if (key == NK_LEFT && s_page != CP_DETECT) { adj_row(-1); return true; }
    return false;   // Esc falls through: framework closes the app
}

static void on_key(int key, char ch)
{
    (void)ch;
    if (key == NK_ENTER) { do_enter(); return; }
    if (s_page == CP_DETECT) return;
    if (key == NK_UP) {
        int n = page_rows();
        if (n > 0) s_row = (s_row + n - 1) % n;
        nucleo_app_request_draw();
        return;
    }
    if (key == NK_DOWN) {
        int n = page_rows();
        if (n > 0) s_row = (s_row + 1) % n;
        nucleo_app_request_draw();
        return;
    }
    if (key == NK_RIGHT) adj_row(+1);
}

static void enter(void)
{
    s_page = CP_DETECT;
    s_row = 0;
    s_hint_page = -1;
    s_key_set = false;
    s_last_poll_us = 0;
    s_last_scan_us = 0;
    nucleo_app_set_hint(caps_hint());
    nucleo_app_set_tab_handler(tab);
    nucleo_app_set_back_handler(back);
    nucleo_app_set_poll_handler(poll);
    nucleo_cap_detect(nucleo_kbd_i2c_bus(), &s_info);
    nucleo_app_request_draw();
}

static void on_exit(void)
{
    if (s_sub_rx) { nucleo_cc1101_idle(); s_sub_rx = false; }
    if (s_info.kind == CAP_KIND_CC1101_NFC) nucleo_nfc_field_off();
}

extern "C" void nucleo_register_caps(void)
{
    static const nucleo_app_def_t app = {
        "caps", "Caps EXT", "Tools", "Panel por modulo: GNSS/LoRa/NFC/Sub-1GHz (info, parametros y acciones)",
        'C', C_BLUE, enter, on_key, nullptr, draw, on_exit, 0,
        nullptr, nullptr
    };
    nucleo_app_register(&app);
}
