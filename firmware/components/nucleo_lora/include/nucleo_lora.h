// nucleo_lora — SX1262 on the Cap LoRa-1262 (ADV EXT header), ESP-IDF native driver.
// SPI2 is shared with the microSD (SCLK G40 / MOSI G14 / MISO G39, the SD bus pins);
// the SX1262 uses NSS=G5, DIO1=G4, RST=G3, BUSY=G6. The FM8625H antenna switch is
// enabled through the cap's PI4IOE5V6408 expander (I2C 0x43, P0 high) on the ADV
// system I2C bus. DIO2 is configured as the RF-switch control by the chip itself.
// Regional defaults: 915 MHz (902-928 band, Americas), SF9 / BW125 / CR4/5, +14 dBm.
// Change freq/power in settings.json under "cap" (lora_freq_mhz, lora_power_dbm)
// or pass a config to nucleo_lora_init().
#pragma once
#include "esp_err.h"
#include "esp_http_server.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float freq_mhz;     // 868..923 supported by the module; default 915.0
    int   sf;           // spreading factor 7..12 (default 9)
    int   bw_khz;       // 125 / 250 / 500 (default 125)
    int   cr;           // coding rate denominator-4: 5..8 (default 5 = 4/5)
    int   power_dbm;    // -9..22 (default 14)
    int   sync_word;    // LoRa sync word high byte (default 0x34 public)
    int   preamble;     // preamble symbols (default 16)
} nucleo_lora_cfg_t;

// Fill defaults (915 MHz / SF9 / BW125 / CR4/5 / +14 dBm / public sync).
void nucleo_lora_cfg_defaults(nucleo_lora_cfg_t *cfg);

// Initialise (idempotent): PI4IOE RF switch (when i2c_bus given), SPI device on the
// SD bus, hard reset, calibration and LoRa modem configuration. i2c_bus is the ADV
// system I2C bus handle (nucleo_kbd_i2c_bus()) or NULL to skip the expander step
// (older Cap LoRa868 without the expander still works). cfg NULL = defaults.
esp_err_t nucleo_lora_init(const nucleo_lora_cfg_t *cfg, void *i2c_bus);
bool      nucleo_lora_present(void);
// Reconfigure the radio in place (freq/SF/BW/CR/power/sync/preamble): standby,
// image calibration for the band, then RF/modem/PA programming. No reboot, no
// SPI re-add. cfg is sanitised to module ranges. ESP_ERR_INVALID_STATE if !ready.
esp_err_t nucleo_lora_reconfigure(const nucleo_lora_cfg_t *cfg);
void      nucleo_lora_cfg_get(nucleo_lora_cfg_t *out);

// Blocking implicit... explicit-header packet send. Waits for TxDone (IRQ status),
// ESP_ERR_TIMEOUT after a generous air-time bound. Returns ESP_ERR_INVALID_SIZE >255.
esp_err_t nucleo_lora_send(const uint8_t *data, size_t len);

// Blocking receive window: puts the chip in RX for timeout_ms, returns the first
// packet into buf (copies min(cap,len)); *rssi_dbm/*snr_db (x10) filled when non-NULL.
// ESP_ERR_TIMEOUT when nothing arrived in the window.
esp_err_t nucleo_lora_recv(uint8_t *buf, size_t cap, int timeout_ms, size_t *out_len,
                           int *rssi_dbm, int *snr_db_x10);

// Packet counters for /api/lora/status and the app.
uint32_t nucleo_lora_tx_count(void);
uint32_t nucleo_lora_rx_count(void);
int      nucleo_lora_last_rssi_dbm(void);
int      nucleo_lora_last_snr_db_x10(void);

// GET /api/lora/status (JSON), POST /api/lora/send (body = raw payload, <=255 B),
// POST /api/lora/recv?timeout_ms=N (JSON/text reply),
// POST /api/lora/config (JSON {freq_mhz,sf,bw_khz,cr,power_dbm,sync_word,preamble},
// applied live + persisted to settings.json "cap"). Auth-gated like other hw APIs.
esp_err_t nucleo_lora_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif
