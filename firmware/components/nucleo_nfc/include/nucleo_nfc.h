// nucleo_nfc — ST25R3916 NFC frontend on the Cap CC1101 & NFC (U219), Cardputer
// ADV EXT header: shared SPI2 (SCK G40 / MOSI G14 / MISO G39), CS=G6, IRQ=G4.
// Minimal NFC-A (ISO14443A) initiator: chip identity, init sequence, REQA/WUPA,
// anticollision levels 1-3 + SELECT, and MIFARE Classic auth (default keys) +
// block read. Analog refinements that live in the chip's Space-B test registers
// (overshoot/undershoot/correlator/EMD) are intentionally not programmed in this
// first version - chip defaults are used (see nucleo_nfc.c note).
#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  uid[10];
    uint8_t  uid_len;    // 4 / 7 / 10
    uint16_t atqa;
    uint8_t  sak;
    bool     collision;  // anticollision reported a collision (more than one tag)
} nucleo_nfc_tag_t;

// Probe-only check (temporary SPI device, removed afterwards): true when an
// ST25R3916 answers its IC identity register (type 5, rev != 0).
bool nucleo_nfc_probe(uint8_t *type_out, uint8_t *rev_out);

// Full init (idempotent): identity check, defensive stop, SetDefault, test-access
// protection command, IO/TX/AAT/field-detector config, oscillator + regulator
// adjust, NFC-A mode/receiver config and field on. ESP_ERR_NOT_FOUND if absent.
esp_err_t nucleo_nfc_init(void);
bool      nucleo_nfc_present(void);

// One NFC-A poll cycle: REQA (or WUPA when wakeup=true), anticollision cascade
// and SELECT. On ESP_OK *out holds UID/ATQA/SAK. Field stays on between calls.
esp_err_t nucleo_nfc_poll_tag(nucleo_nfc_tag_t *out, bool wakeup);

// MIFARE Classic: authenticate sector containing `block` with key A (tries the
// factory FF..FF key, then A0A1A2A3A4A5), then read the 16-byte block.
// *out16 must hold 16 bytes. ESP_ERR_TIMEOUT when no auth key worked / no reply.
esp_err_t nucleo_nfc_mifare_read(uint8_t block, const nucleo_nfc_tag_t *tag, uint8_t out16[16]);

// Stop all activities and turn the RF field off (TX/RX enable bits cleared).
void nucleo_nfc_field_off(void);
// Turn the RF field on/off (initial-field-on command + TX/RX enable bits).
void nucleo_nfc_set_field(bool on);
bool nucleo_nfc_field_on(void);

#ifdef __cplusplus
}
#endif
