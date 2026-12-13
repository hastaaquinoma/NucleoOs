// nucleo_cap — which Cap module is fitted to the Cardputer ADV EXT header?
// Only one Cap can be mounted at a time:
//  - Cap LoRa-1262 (U214): SX1262 + GNSS ATGM336H, identified by its PI4IOE5V6408
//    expander at I2C 0x43 (also: SX1262 answers, GNSS sentences arrive).
//  - Cap CC1101 & NFC (U219): CC1101 sub-GHz (CS G5) + ST25R3916 NFC (CS G6),
//    identified by CC1101 VERSION/PARTNUM and/or the ST25R3916 IC identity.
// Detection is ordered so probing never disturbs the wrong chip: the I2C 0x43
// check runs first, and only when it does not answer are the CC1101/NFC SPI
// probes issued (their CS pins overlap the SX1262's on the LoRa cap).
#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CAP_KIND_NONE = 0,       // nothing recognised on the EXT header
    CAP_KIND_LORA_GNSS,      // Cap LoRa-1262 (SX1262 + ATGM336H GNSS)
    CAP_KIND_CC1101_NFC,     // Cap CC1101 & NFC (CC1101 + ST25R3916)
    CAP_KIND_UNKNOWN,        // something answered but could not be classified
} nucleo_cap_kind_t;

typedef struct {
    nucleo_cap_kind_t kind;
    bool     pi4ioe_ack;        // I2C 0x43 answered
    bool     sx1262_ok;         // nucleo_lora_present()
    bool     gnss_seen;         // GNSS sentences received (ever, while running)
    uint32_t gnss_sentences;
    bool     cc1101_ok;         // CC1101 VERSION/PARTNUM valid
    uint8_t  cc1101_version;
    bool     nfc_ok;            // ST25R3916 identity valid
    uint8_t  nfc_type, nfc_rev;
} nucleo_cap_info_t;

// i2c_bus: ADV system I2C handle (nucleo_kbd_i2c_bus()) or NULL to skip the 0x43 probe.
nucleo_cap_kind_t nucleo_cap_detect(void *i2c_bus, nucleo_cap_info_t *info_out);
// Last detection result (boot detection runs in main before GNSS/LoRa init).
nucleo_cap_kind_t nucleo_cap_kind(void);
const char *nucleo_cap_kind_name(nucleo_cap_kind_t kind);

#ifdef __cplusplus
}
#endif
