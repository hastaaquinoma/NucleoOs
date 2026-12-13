// nucleo_gps — GNSS receiver on the Cap LoRa-1262 (ATGM336H @ AT6668), heard over UART2
// on the ADV EXT header (host RX=GPIO15, TX=GPIO13, 115200 8N1, NMEA 0183, multi-GNSS:
// GPS/QZSS/BDS/GALILEO/GLONASS). A small parser task keeps the latest fix + satellite
// table; the GPS app and /api/gps read them. No module fitted (or no sky view) simply
// reads as "no sentences yet" — the UART is quiet, nothing errors.
#pragma once
#include "esp_err.h"
#include "esp_http_server.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char    sys[3];     // talker system: "GP" GPS, "GL" GLONASS, "GA" Galileo, "BD" BeiDou, "GQ" QZSS, "GN" combined
    uint8_t prn;
    int16_t elev;       // degrees above horizon
    int16_t azim;       // degrees clockwise from north
    uint8_t snr;        // dB-Hz (0 = not tracked)
    bool    used;       // in the position solution (from GSA)
} nucleo_gps_sat_t;

typedef struct {
    bool     present;        // NMEA sentences seen within the last 3 s
    bool     fix;            // GGA quality > 0 (or RMC status 'A')
    int      fix_quality;    // GGA quality indicator (0 none, 1 GPS, 2 DGPS, 4 RTK fixed, ...)
    double   lat_deg, lon_deg;
    float    alt_m;
    float    speed_kmh;      // from RMC (knots * 1.852)
    float    course_deg;     // from RMC
    int      year, month, day, hour, min, sec;   // UTC from RMC
    int      sats_used;      // GGA satellites in use
    int      sats_view;      // GSV satellites in view (tracked table size)
    float    hdop, pdop, vdop;
    uint32_t sentences;      // total valid (checksum-ok) sentences seen
    uint32_t age_ms;         // ms since the last valid sentence
} nucleo_gps_state_t;

// Start UART2 + the parser task (idempotent). Settings-gated (cap.gps.enabled, default on)
// and skipped while the EXT external display owns G13/G15. Returns ESP_OK when running.
esp_err_t nucleo_gps_init(void);

// Snapshot the latest state (zeros when never initialised). Returns false if no sentence
// has EVER been received (no module / no power), true with the last known fix otherwise
// (check `present`/`age_ms` for freshness).
bool nucleo_gps_get(nucleo_gps_state_t *out);

// Copy the satellite table (GSV, per system). Returns the SATELLITE count copied (<= max).
int nucleo_gps_sats(nucleo_gps_sat_t *out, int max);

// ---- satellite CSV log ---------------------------------------------------------------
// Periodically (default every 10 s while a fix/sentences are present) appends one row
// per satellite in view to /sd/data/gps/satlog-<YYYYMMDD>.csv (UTC date from the fix;
// satlog-boot.csv before any fix): utc,sys,prn,elev_deg,azim_deg,snr_dbhz,used,fix,
// lat,lon,alt_m,sats_used,sats_view,hdop,speed_kmh,course_deg. Files rotate at 8 MB
// (.1 suffix keeps the previous one). Default ON; toggle from the GPS app (Datos, 'c')
// or POST /api/gps/log?enabled=0|1&interval_s=N.
typedef struct {
    bool     enabled;
    int      interval_s;
    uint32_t rows;          // satellite rows written since boot
    char     path[64];      // last file written ("" if none yet)
} nucleo_gps_csv_status_t;

void nucleo_gps_csv_status(nucleo_gps_csv_status_t *out);
// interval_s <= 0 keeps the current interval; valid range clamped to 1..3600.
esp_err_t nucleo_gps_csv_set(bool enabled, int interval_s);

// Send one raw line (with CRLF appended if missing) to the GNSS module over
// UART2 TX. ESP_ERR_INVALID_STATE when the UART task is not running.
esp_err_t nucleo_gps_send_raw(const char *line);
// CASIC restart: mode 0 = hot, 1 = warm, 3 = cold ($PCAS10,<mode> with checksum).
esp_err_t nucleo_gps_restart(int mode);

// Register routes: GET /api/gps, POST /api/gps/log (auth-gated, like the other hw APIs).
esp_err_t nucleo_gps_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif
