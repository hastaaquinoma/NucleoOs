// nucleo_cc1101 — TI CC1101 sub-GHz transceiver on the Cap CC1101 & NFC (U219),
// Cardputer ADV EXT header: shared SPI2 (SCK G40 / MOSI G14 / MISO G39), CS=G5,
// GDO0=G15, RF_SW0=G13 (host GPIO), RF_SW1 driven by the CC1101's own GDO2 pin
// (IOCFG2 function HW_TO_0 | invert, per the official M5 example). Bands are
// selected by the RF switch pair: 315 (0/1), 433 (1/0), 868/915 (1/1).
// Modem programming follows TI's datasheet formulas (the same math RadioLib
// uses): FREQ = freq*2^16/26MHz, exp/mant for bitrate/deviation, RX BW table,
// PA table per band. Sync word 0x12AD, CRC on, variable length, append status.
#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float freq_mhz;     // carrier (315/433.92/868.1/915 presets; 300-928 in bands)
    int   baud;         // symbol rate (default 2400)
    int   deviation_hz; // FSK deviation (default 25400)
    int   rx_bw_hz;     // receiver bandwidth (default 58000)
    int   power_dbm;    // one of -30,-20,-15,-10,0,5,7,10 (default 10)
    int   modulation;   // 0 = 2-FSK (default), 1 = GFSK
    int   preamble_bits;// 16/24/32/48/64/96/128/192 (default 16)
} nucleo_cc1101_cfg_t;

void nucleo_cc1101_cfg_defaults(nucleo_cc1101_cfg_t *cfg);

// Probe-only check (temporary SPI device, removed afterwards): true when a CC1101
// answers VERSION (0x14/0x04/0x17/0x03) with PARTNUM 0x00. *version_out may be NULL.
bool nucleo_cc1101_probe(uint8_t *version_out);

// Full init (idempotent): reset, modem config, band switches for cfg frequency.
// Returns ESP_ERR_NOT_FOUND when no chip answers.
esp_err_t nucleo_cc1101_init(const nucleo_cc1101_cfg_t *cfg);
bool      nucleo_cc1101_present(void);
void      nucleo_cc1101_cfg_get(nucleo_cc1101_cfg_t *out);

// Live setters (chip goes to idle first; band switches follow the frequency).
esp_err_t nucleo_cc1101_set_freq(float freq_mhz);
esp_err_t nucleo_cc1101_set_bitrate(int baud);
esp_err_t nucleo_cc1101_set_power(int power_dbm);       // snapped to the allowed steps
esp_err_t nucleo_cc1101_set_modulation(int modulation); // 0=2FSK 1=GFSK
esp_err_t nucleo_cc1101_set_deviation(int deviation_hz); // clamped 1587..380800
esp_err_t nucleo_cc1101_set_rx_bw(int rx_bw_hz);         // clamped 58000..812000
esp_err_t nucleo_cc1101_set_preamble(int preamble_bits); // one of 16/24/32/48/64/96/128/192

// Blocking transmit (<=60 bytes so one FIFO fill suffices): variable-length
// packet with CRC, waits for MARCSTATE idle with an airtime-based timeout.
esp_err_t nucleo_cc1101_tx(const uint8_t *data, size_t len);

// RX: start listening (flush, GDO0=pkt-end, band switches, SRX). rx_poll is
// non-blocking: ESP_OK + packet when one arrived (RX restarts automatically),
// ESP_ERR_TIMEOUT when the FIFO is still empty, ESP_ERR_INVALID_STATE when not
// started. rssi_dbx2 = RSSI*2 dBm, lqi 0..127, crc_ok as sent by the radio.
esp_err_t nucleo_cc1101_rx_start(void);
esp_err_t nucleo_cc1101_rx_poll(uint8_t *buf, size_t cap, size_t *out_len,
                                int *rssi_dbx2, int *lqi, bool *crc_ok);
void      nucleo_cc1101_idle(void);   // SIDLE (stop TX/RX)

uint32_t nucleo_cc1101_tx_count(void);
uint32_t nucleo_cc1101_rx_count(void);

#ifdef __cplusplus
}
#endif
