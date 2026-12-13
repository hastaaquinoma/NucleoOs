// nucleo_cap — EXT Cap identification. See the header for the probe order.
#include "nucleo_cap.h"
#include "nucleo_gps.h"
#include "nucleo_lora.h"
#include "nucleo_cc1101.h"
#include "nucleo_nfc.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "nucleo_cap";
static nucleo_cap_kind_t s_kind = CAP_KIND_NONE;

const char *nucleo_cap_kind_name(nucleo_cap_kind_t kind)
{
    switch (kind) {
        case CAP_KIND_LORA_GNSS:  return "lora_gnss";
        case CAP_KIND_CC1101_NFC: return "cc1101_nfc";
        case CAP_KIND_UNKNOWN:    return "unknown";
        default:                  return "none";
    }
}

nucleo_cap_kind_t nucleo_cap_kind(void) { return s_kind; }

nucleo_cap_kind_t nucleo_cap_detect(void *i2c_bus, nucleo_cap_info_t *info_out)
{
    nucleo_cap_info_t info;
    memset(&info, 0, sizeof(info));
    info.kind = CAP_KIND_NONE;

    if (i2c_bus) {
        i2c_master_dev_handle_t dev = NULL;
        i2c_device_config_t dc = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x43,
                                   .scl_speed_hz = 100000 };
        if (i2c_master_bus_add_device((i2c_master_bus_handle_t)i2c_bus, &dc, &dev) == ESP_OK) {
            // Retry: one transient NACK must never fall through to the SPI probes
            // (an SX1262 status byte can imitate a CC1101 VERSION register).
            for (int i = 0; i < 3 && !info.pi4ioe_ack; i++) {
                info.pi4ioe_ack = (i2c_master_probe((i2c_master_bus_handle_t)i2c_bus, 0x43, 50) == ESP_OK);
                if (!info.pi4ioe_ack) vTaskDelay(pdMS_TO_TICKS(20));
            }
            i2c_master_bus_rm_device(dev);
        }
    }
    info.sx1262_ok = nucleo_lora_present();
    {
        nucleo_gps_state_t gs;
        if (nucleo_gps_get(&gs)) {
            info.gnss_seen = true;
            info.gnss_sentences = gs.sentences;
        }
    }

    if (info.pi4ioe_ack || info.sx1262_ok || info.gnss_seen) {
        // LoRa-1262 cap fitted: do NOT probe CC1101/NFC over SPI - on this cap the
        // SX1262 owns CS=G5 and would be disturbed by CC1101-framed bytes.
        info.kind = CAP_KIND_LORA_GNSS;
    } else {
        info.cc1101_ok = nucleo_cc1101_probe(&info.cc1101_version);
        info.nfc_ok = nucleo_nfc_probe(&info.nfc_type, &info.nfc_rev);
        if (info.cc1101_ok || info.nfc_ok)
            info.kind = CAP_KIND_CC1101_NFC;
    }

    s_kind = info.kind;
    if (info_out) *info_out = info;
    ESP_LOGW(TAG, "cap=%s pi4ioe=%d sx1262=%d gnss=%lu cc1101=%d(0x%02x) nfc=%d(t%u r%u)",
             nucleo_cap_kind_name(info.kind), info.pi4ioe_ack, info.sx1262_ok,
             (unsigned long)info.gnss_sentences, info.cc1101_ok, info.cc1101_version,
             info.nfc_ok, info.nfc_type, info.nfc_rev);
    return info.kind;
}
