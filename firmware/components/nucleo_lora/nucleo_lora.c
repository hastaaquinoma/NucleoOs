// nucleo_lora — SX1262 (Cap LoRa-1262) over SPI2 shared with the microSD.
// See include/nucleo_lora.h for the wiring. Command set per Semtech SX1261/2 DS
// (opcodes cross-checked against RadioLib's SX126x tables).
#include "nucleo_lora.h"
#include "nucleo_prefs.h"   // persist cap.* on POST /api/lora/config
#include "cJSON.h"
#include "nucleo_board.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdlib.h>

static const char *TAG = "nucleo_lora";

#define PIN_NSS  5
#define PIN_DIO1 4
#define PIN_RST  3
#define PIN_BUSY 6
#define IOEXP_ADDR 0x43

// SX1262 opcodes
#define CMD_SET_STANDBY        0x80
#define CMD_SET_RX             0x82
#define CMD_SET_TX             0x83
#define CMD_SET_RF_FREQ        0x86
#define CMD_SET_PACKET_TYPE    0x8A
#define CMD_SET_MODULATION     0x8B
#define CMD_SET_PACKET_PARAMS  0x8C
#define CMD_SET_TX_PARAMS      0x8E
#define CMD_SET_BUFFER_BASE    0x8F
#define CMD_SET_PA_CONFIG      0x95
#define CMD_SET_REGULATOR      0x96
#define CMD_SET_DIO3_TCXO      0x97
#define CMD_CALIBRATE_IMAGE    0x98
#define CMD_SET_DIO2_RFSW      0x9D
#define CMD_NOP                0x00
#define CMD_CLEAR_IRQ          0x02
#define CMD_SET_DIO_IRQ        0x08
#define CMD_WRITE_BUFFER       0x0E
#define CMD_GET_IRQ            0x12
#define CMD_GET_RX_BUF_STATUS  0x13
#define CMD_GET_PACKET_STATUS  0x14
#define CMD_READ_BUFFER        0x1E
#define CMD_WRITE_REGISTER     0x0D
#define CMD_READ_REGISTER      0x1D
#define CMD_CALIBRATE          0x89
#define CMD_GET_STATUS         0xC0

#define IRQ_TX_DONE  0x0001
#define IRQ_RX_DONE  0x0002
#define IRQ_TIMEOUT  0x0200
#define IRQ_ALL      0x03FF

static spi_device_handle_t s_spi;
static nucleo_lora_cfg_t   s_cfg;
static bool                s_ready;
static SemaphoreHandle_t   s_lock;
static uint32_t            s_tx_count, s_rx_count;
static int                 s_last_rssi, s_last_snr_x10;

void nucleo_lora_cfg_defaults(nucleo_lora_cfg_t *cfg)
{
    cfg->freq_mhz = 915.0f; cfg->sf = 9; cfg->bw_khz = 125; cfg->cr = 5;
    cfg->power_dbm = 14; cfg->sync_word = 0x34; cfg->preamble = 16;
}
bool nucleo_lora_present(void) { return s_ready; }
void nucleo_lora_cfg_get(nucleo_lora_cfg_t *out) { if (out) *out = s_cfg; }
uint32_t nucleo_lora_tx_count(void) { return s_tx_count; }
uint32_t nucleo_lora_rx_count(void) { return s_rx_count; }
int nucleo_lora_last_rssi_dbm(void) { return s_last_rssi; }
int nucleo_lora_last_snr_db_x10(void) { return s_last_snr_x10; }

static bool wait_busy(int timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_BUSY)) {
        if ((esp_timer_get_time() - t0) / 1000 > timeout_ms) return false;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return true;
}

// One SPI transaction: tx[0..n), rx gets the same number of bytes (rx may be NULL).
// Status byte lands in rx[1] for command reads. tx/rx buffers stay caller-owned.
static esp_err_t spi_xfer(const uint8_t *tx, int n, uint8_t *rx)
{
    wait_busy(500);
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (size_t)n * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_polling_transmit(s_spi, &t);
}
static esp_err_t cmd(const uint8_t *params, int np)
{
    uint8_t tx[16];
    tx[0] = params[0];
    memcpy(tx + 1, params + 1, (size_t)(np - 1));
    return spi_xfer(tx, np, NULL);
}
// Read `np` response bytes after opcode+status (command reads: rx[2..]).
static esp_err_t cmd_read(uint8_t opcode, uint8_t *resp, int nr)
{
    uint8_t tx[40] = { 0 }, rx[40] = { 0 };
    tx[0] = opcode;
    esp_err_t e = spi_xfer(tx, 2 + nr, rx);
    if (e == ESP_OK && resp) memcpy(resp, rx + 2, (size_t)nr);
    return e;
}
static esp_err_t reg_write(uint16_t addr, const uint8_t *data, int n)
{
    uint8_t tx[8];
    tx[0] = CMD_WRITE_REGISTER; tx[1] = (uint8_t)(addr >> 8); tx[2] = (uint8_t)addr;
    memcpy(tx + 3, data, (size_t)n);
    return spi_xfer(tx, 3 + n, NULL);
}
static void reg_rmw(uint16_t addr, uint8_t mask_set)
{
    uint8_t rx[6] = { 0 }, cur = 0;
    uint8_t tx[4] = { CMD_READ_REGISTER, (uint8_t)(addr >> 8), (uint8_t)addr, 0 };
    if (spi_xfer(tx, 4, rx) == ESP_OK) cur = rx[3];
    uint8_t v = cur | mask_set;
    reg_write(addr, &v, 1);
}

// ---- PI4IOE5V6408: P0 high enables the FM8625H antenna switch -------------------------------
static esp_err_t ioexp_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(dev, b, 2, 100);
}
static esp_err_t ioexp_rmw(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t set_bits, uint8_t clr_bits)
{
    uint8_t cur = 0;
    if (i2c_master_transmit_receive(dev, &reg, 1, &cur, 1, 100) != ESP_OK) return ESP_FAIL;
    return ioexp_write(dev, reg, (uint8_t)((cur | set_bits) & ~clr_bits));
}
static void rf_switch_on(void *i2c_bus)
{
    if (!i2c_bus) return;
    i2c_master_dev_handle_t dev = NULL;
    i2c_device_config_t dc = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = IOEXP_ADDR,
                               .scl_speed_hz = 100000 };
    if (i2c_master_bus_add_device((i2c_master_bus_handle_t)i2c_bus, &dc, &dev) != ESP_OK) {
        ESP_LOGW(TAG, "PI4IOE5V6408 (0x43) absent - RF switch step skipped (Cap LoRa868?)");
        return;
    }
    // direction: P0 output | un-high-Z P0 | drive P0 high (registers 0x03 / 0x07 / 0x05)
    esp_err_t e1 = ioexp_rmw(dev, 0x03, 0x01, 0x00);
    esp_err_t e2 = ioexp_rmw(dev, 0x07, 0x00, 0x01);
    esp_err_t e3 = ioexp_write(dev, 0x05, 0x01);
    ESP_LOGI(TAG, "PI4IOE P0 RF switch on (err %d/%d/%d)", (int)e1, (int)e2, (int)e3);
    i2c_master_bus_rm_device(dev);
}

// ---- bring-up ------------------------------------------------------------------------------------
static esp_err_t add_spi_device(void)
{
    spi_device_interface_config_t dc;
    memset(&dc, 0, sizeof(dc));
    dc.clock_speed_hz = 4000000;
    dc.mode = 0;
    dc.spics_io_num = PIN_NSS;
    dc.queue_size = 4;
    esp_err_t e = spi_bus_add_device(NUCLEO_SD_SPI_HOST, &dc, &s_spi);
    if (e == ESP_ERR_INVALID_STATE) {           // SD bus not up yet this boot: bring it up like the SD driver
        spi_bus_config_t bus;
        memset(&bus, 0, sizeof(bus));
        bus.mosi_io_num = NUCLEO_SD_PIN_MOSI; bus.miso_io_num = NUCLEO_SD_PIN_MISO;
        bus.sclk_io_num = NUCLEO_SD_PIN_SCLK; bus.quadwp_io_num = -1; bus.quadhd_io_num = -1;
        bus.max_transfer_sz = 4000;
        if (spi_bus_initialize(NUCLEO_SD_SPI_HOST, &bus, SPI_DMA_CH_AUTO) == ESP_OK)
            e = spi_bus_add_device(NUCLEO_SD_SPI_HOST, &dc, &s_spi);
    }
    return e;
}

static uint8_t bw_code(int khz)
{
    // SX1262 LoRa BW codes (Semtech): 7.8=0x00 15.6=0x01 31.25=0x02 62.5=0x03 125=0x04 250=0x05 500=0x06
    return khz >= 500 ? 0x06 : khz >= 250 ? 0x05 : khz >= 62 ? 0x04 : 0x03;
}

static void cfg_sanitize(nucleo_lora_cfg_t *c)
{
    if (c->sf < 7) c->sf = 7;
    if (c->sf > 12) c->sf = 12;
    if (c->bw_khz != 125 && c->bw_khz != 250 && c->bw_khz != 500) c->bw_khz = 125;
    if (c->cr < 5) c->cr = 5;
    if (c->cr > 8) c->cr = 8;
    if (c->power_dbm < -9) c->power_dbm = -9;
    if (c->power_dbm > 22) c->power_dbm = 22;
    if (c->sync_word < 0 || c->sync_word > 255) c->sync_word = 0x34;
    if (c->preamble < 4) c->preamble = 4;
    if (c->preamble > 60) c->preamble = 60;
    if (c->freq_mhz < 860.0f || c->freq_mhz > 930.0f) c->freq_mhz = 915.0f;
}

// Program the radio from *c (chip in standby, packet type already LoRa):
// image calibration for the band, RF freq, PA/TX params, modulation, sync word,
// buffer bases and packet params. Shared by init and live reconfigure.
static void apply_radio_cfg(const nucleo_lora_cfg_t *c)
{
    uint32_t fmhz = (uint32_t)c->freq_mhz;
    uint8_t cal[2] = { 0, 0 };
    if (fmhz >= 902 && fmhz <= 928) { cal[0] = 0xE1; cal[1] = 0xE9; }
    else if (fmhz >= 863 && fmhz <= 870) { cal[0] = 0xD7; cal[1] = 0xDB; }
    else if (fmhz >= 779 && fmhz <= 787) { cal[0] = 0xC1; cal[1] = 0xC5; }
    else if (fmhz >= 470 && fmhz <= 510) { cal[0] = 0x75; cal[1] = 0x81; }
    else if (fmhz >= 430 && fmhz <= 440) { cal[0] = 0x6B; cal[1] = 0x6F; }
    if (cal[0]) cmd((uint8_t[]){ CMD_CALIBRATE_IMAGE, cal[0], cal[1] }, 3);
    wait_busy(500);

    uint32_t f_hz = (uint32_t)(c->freq_mhz * 1000000.0f + 0.5f);
    uint32_t freg = (uint32_t)(((uint64_t)f_hz * (1ULL << 25)) / 32000000ULL);
    cmd((uint8_t[]){ CMD_SET_RF_FREQ, (uint8_t)(freg >> 24), (uint8_t)(freg >> 16),
                     (uint8_t)(freg >> 8), (uint8_t)freg }, 5);

    // PA config (SX1262: duty 0x04, hpMax 0x07, deviceSel 0, paLut 0x01) + TX params (ramp 200us)
    cmd((uint8_t[]){ CMD_SET_PA_CONFIG, 0x04, 0x07, 0x00, 0x01 }, 5);
    cmd((uint8_t[]){ CMD_SET_TX_PARAMS, (uint8_t)c->power_dbm, 0x04 }, 3);

    // modulation: SF, BW, CR(1=4/5), LDRO (symbol >16ms: SF>=11 at BW125)
    int ldro = (c->sf >= 11 && c->bw_khz <= 125) || (c->sf >= 12 && c->bw_khz <= 250);
    cmd((uint8_t[]){ CMD_SET_MODULATION, (uint8_t)c->sf, bw_code(c->bw_khz),
                     (uint8_t)(c->cr - 4), (uint8_t)(ldro ? 1 : 0) }, 5);

    // sync word (public 0x34 -> regs 0x34/0x44; private 0x12 -> 0x14/0x24)
    uint8_t sw[2] = { (uint8_t)c->sync_word, (uint8_t)(c->sync_word + 0x10) };
    reg_write(0x0740, sw, 2);

    // buffer bases TX=0 RX=128
    cmd((uint8_t[]){ CMD_SET_BUFFER_BASE, 0x00, 0x80 }, 3);

    // packet params: preamble, explicit header, payload 0 (per-packet), CRC on, standard IQ
    cmd((uint8_t[]){ CMD_SET_PACKET_PARAMS, 0, (uint8_t)c->preamble, 0x00, 0x00, 0x01, 0x00 }, 7);
}

esp_err_t nucleo_lora_init(const nucleo_lora_cfg_t *cfg, void *i2c_bus)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (s_ready) return ESP_OK;
    nucleo_lora_cfg_defaults(&s_cfg);
    if (cfg) s_cfg = *cfg;
    cfg_sanitize(&s_cfg);

    gpio_config_t io = { .pin_bit_mask = (1ULL << PIN_RST), .mode = GPIO_MODE_OUTPUT,
                         .pull_up_en = 0, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&io);
    gpio_set_level(PIN_RST, 1);
    gpio_config_t ii = { .pin_bit_mask = (1ULL << PIN_BUSY) | (1ULL << PIN_DIO1), .mode = GPIO_MODE_INPUT,
                         .pull_up_en = 0, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&ii);

    rf_switch_on(i2c_bus);

    esp_err_t e = add_spi_device();
    if (e != ESP_OK) { ESP_LOGW(TAG, "SPI device add failed: %s", esp_err_to_name(e)); return e; }

    // hard reset: RST low >=100us, then wait BUSY low (chip ready)
    gpio_set_level(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(PIN_RST, 1);
    if (!wait_busy(500)) { ESP_LOGW(TAG, "SX1262 BUSY stuck after reset - module absent?"); return ESP_ERR_NOT_FOUND; }

    // liveness: the status byte is the SECOND byte clocked out (byte 0 is RFU),
    // so a NOP needs a dummy second byte to actually read it.
    uint8_t nop_tx[2] = { CMD_NOP, 0x00 }, nop_rx[2] = { 0, 0 };
    spi_xfer(nop_tx, 2, nop_rx);
    uint8_t status = nop_rx[1];
    if (status == 0x00 || status == 0xFF) {
        ESP_LOGW(TAG, "SX1262 status 0x%02x - not answering, module absent?", status);
        return ESP_ERR_NOT_FOUND;
    }

    // standby (RC), DC-DC regulator, calibrate all
    cmd((uint8_t[]){ CMD_SET_STANDBY, 0x00 }, 2);
    cmd((uint8_t[]){ CMD_SET_REGULATOR, 0x01 }, 2);
    cmd((uint8_t[]){ CMD_CALIBRATE, 0x7F }, 2);
    wait_busy(500);
    // TCXO on DIO3 at 1.8 V (Stamp module), DIO2 = RF switch control
    cmd((uint8_t[]){ CMD_SET_DIO3_TCXO, 0x02, 0x64 }, 3);
    cmd((uint8_t[]){ CMD_SET_DIO2_RFSW, 0x01 }, 2);
    // packet type LoRa + image calibration for the band
    cmd((uint8_t[]){ CMD_SET_PACKET_TYPE, 0x01 }, 2);
    apply_radio_cfg(&s_cfg);

    // DIO1 carries TxDone/RxDone/Timeout (+ preamble/sync/header for the app counters)
    uint16_t m = IRQ_ALL;
    cmd((uint8_t[]){ CMD_SET_DIO_IRQ, (uint8_t)(m >> 8), (uint8_t)m,
                     (uint8_t)(m >> 8), (uint8_t)m, 0, 0, 0, 0 }, 9);
    cmd((uint8_t[]){ CMD_CLEAR_IRQ, 0xFF, 0xFF }, 3);

    s_ready = true;
    (void)reg_rmw;   // (kept for future register tweaks)
    ESP_LOGI(TAG, "SX1262 ready: %.1f MHz SF%d BW%d CR4/%d %+d dBm sync 0x%02x",
             (double)s_cfg.freq_mhz, s_cfg.sf, s_cfg.bw_khz, s_cfg.cr, s_cfg.power_dbm, s_cfg.sync_word);
    return ESP_OK;
}

static uint16_t irq_status(void)
{
    uint8_t r[2] = { 0, 0 };
    cmd_read(CMD_GET_IRQ, r, 2);
    return (uint16_t)((r[0] << 8) | r[1]);
}
static void standby_rc(void) { cmd((uint8_t[]){ CMD_SET_STANDBY, 0x00 }, 2); wait_busy(200); }

esp_err_t nucleo_lora_reconfigure(const nucleo_lora_cfg_t *cfg)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (!cfg) return ESP_ERR_INVALID_ARG;
    nucleo_lora_cfg_t nc = *cfg;
    cfg_sanitize(&nc);
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    standby_rc();
    s_cfg = nc;
    apply_radio_cfg(&s_cfg);
    cmd((uint8_t[]){ CMD_CLEAR_IRQ, 0xFF, 0xFF }, 3);
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "reconfigured: %.1f MHz SF%d BW%d CR4/%d %+d dBm sync 0x%02x pre %d",
             (double)s_cfg.freq_mhz, s_cfg.sf, s_cfg.bw_khz, s_cfg.cr, s_cfg.power_dbm,
             s_cfg.sync_word, s_cfg.preamble);
    return ESP_OK;
}

esp_err_t nucleo_lora_send(const uint8_t *data, size_t len)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (!data || len == 0 || len > 255) return ESP_ERR_INVALID_SIZE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10000)) != pdTRUE) return ESP_ERR_TIMEOUT;

    standby_rc();
    // packet params with this payload length (explicit header carries it, but the
    // SX1262 wants the expected length for TX too)
    cmd((uint8_t[]){ CMD_SET_PACKET_PARAMS, 0, (uint8_t)s_cfg.preamble, 0x00,
                     (uint8_t)len, 0x01, 0x00 }, 7);
    // write buffer at offset 0
    static uint8_t txb[260];
    txb[0] = CMD_WRITE_BUFFER; txb[1] = 0x00;
    memcpy(txb + 2, data, len);
    spi_xfer(txb, (int)len + 2, NULL);
    cmd((uint8_t[]){ CMD_CLEAR_IRQ, 0xFF, 0xFF }, 3);
    // SetTx with 3-byte timeout = 0 (no timeout; we bound the wait ourselves)
    cmd((uint8_t[]){ CMD_SET_TX, 0, 0, 0 }, 4);

    esp_err_t e = ESP_ERR_TIMEOUT;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) / 1000000 < 10) {
        // BUSY stays high for the whole transmission and the chip ignores SPI then,
        // so only talk once BUSY drops or DIO1 fires.
        if (!gpio_get_level(PIN_BUSY) || gpio_get_level(PIN_DIO1)) {
            uint16_t s = irq_status();
            if (s & IRQ_TX_DONE) { e = ESP_OK; break; }
            if (s & IRQ_TIMEOUT) break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (e == ESP_OK) s_tx_count++;
    standby_rc();
    xSemaphoreGive(s_lock);
    return e;
}

esp_err_t nucleo_lora_recv(uint8_t *buf, size_t cap, int timeout_ms, size_t *out_len,
                           int *rssi_dbm, int *snr_db_x10)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(30000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    standby_rc();
    // RX packet params: explicit header, payload len byte ignored (0x00 in explicit mode
    // means "from header" only when... the chip uses the header length; keep 255 max buf)
    cmd((uint8_t[]){ CMD_SET_PACKET_PARAMS, 0, (uint8_t)s_cfg.preamble, 0x00, 0xFF, 0x01, 0x00 }, 7);
    cmd((uint8_t[]){ CMD_CLEAR_IRQ, 0xFF, 0xFF }, 3);
    // SetRx timeout in 15.625us units: ms * 64
    uint32_t tu = (uint32_t)(timeout_ms > 0 ? timeout_ms * 64 : 0);
    cmd((uint8_t[]){ CMD_SET_RX, (uint8_t)(tu >> 16), (uint8_t)(tu >> 8), (uint8_t)tu }, 4);

    esp_err_t e = ESP_ERR_TIMEOUT;
    int64_t t0 = esp_timer_get_time();
    int budget_ms = timeout_ms > 0 ? timeout_ms + 2000 : 65000;
    while ((esp_timer_get_time() - t0) / 1000 < budget_ms) {
        if (!gpio_get_level(PIN_BUSY) || gpio_get_level(PIN_DIO1)) {
            uint16_t s = irq_status();
            if (s & IRQ_RX_DONE) { e = ESP_OK; break; }
            if (s & IRQ_TIMEOUT) break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (e == ESP_OK) {
        uint8_t st[2] = { 0, 0 };
        cmd_read(CMD_GET_RX_BUF_STATUS, st, 2);       // st[0]=len, st[1]=rx start ptr
        uint8_t ps[4] = { 0, 0, 0, 0 };
        cmd_read(CMD_GET_PACKET_STATUS, ps, 4);       // rssiPkt, snrPkt, signalRssi, channelRssi (raw)
        int rssi = -(int8_t)ps[0] / 2;
        int snr = (int8_t)ps[1];
        s_last_rssi = rssi;
        s_last_snr_x10 = snr * 10 / 4 * 1;            // raw is SNR*4 in 0.25 dB steps -> x10 below
        s_last_snr_x10 = (snr * 10) / 4;
        size_t n = st[0];
        if (buf && cap) {
            static uint8_t rxb[260];
            rxb[0] = CMD_READ_BUFFER; rxb[1] = st[1]; rxb[2] = 0;
            uint8_t rxr[264] = { 0 };
            spi_xfer(rxb, (int)(3 + (n < sizeof(rxb) - 3 ? n : sizeof(rxb) - 3)), rxr);
            size_t cpy = n < cap ? n : cap;
            memcpy(buf, rxr + 3, cpy);
        }
        if (out_len) *out_len = n;
        if (rssi_dbm) *rssi_dbm = rssi;
        if (snr_db_x10) *snr_db_x10 = s_last_snr_x10;
        s_rx_count++;
    }
    standby_rc();
    xSemaphoreGive(s_lock);
    return e;
}

// ---- HTTP ----------------------------------------------------------------------------
static esp_err_t status_get(httpd_req_t *req)
{
    char body[512];
    snprintf(body, sizeof(body),
        "{\"present\":%s,\"freq_mhz\":%.1f,\"sf\":%d,\"bw_khz\":%d,\"cr\":4/%d,\"power_dbm\":%d,"
        "\"sync_word\":%d,\"preamble\":%d,\"tx\":%lu,\"rx\":%lu,\"last_rssi\":%d,\"last_snr\":%.1f}",
        s_ready ? "true" : "false", (double)s_cfg.freq_mhz, s_cfg.sf, s_cfg.bw_khz, s_cfg.cr,
        s_cfg.power_dbm, s_cfg.sync_word, s_cfg.preamble,
        (unsigned long)s_tx_count, (unsigned long)s_rx_count, s_last_rssi, s_last_snr_x10 / 10.0);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}
static esp_err_t send_post(httpd_req_t *req)
{
    if (!s_ready) { httpd_resp_set_status(req, "503 Service Unavailable"); return httpd_resp_sendstr(req, "{\"error\":\"lora not initialised\"}"); }
    if (req->content_len <= 0 || req->content_len > 255) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"payload 1..255 bytes\"}");
    }
    uint8_t buf[255];
    int got = 0;
    while (got < req->content_len) {
        int r = httpd_req_recv(req, (char *)buf + got, (size_t)(req->content_len - got));
        if (r <= 0) break;
        got += r;
    }
    esp_err_t e = nucleo_lora_send(buf, (size_t)got);
    httpd_resp_set_type(req, "application/json");
    if (e != ESP_OK) httpd_resp_set_status(req, "500 Internal Server Error");
    char b[64];
    snprintf(b, sizeof(b), "{\"sent\":%d,\"error\":%d}", e == ESP_OK ? got : 0, (int)e);
    return httpd_resp_sendstr(req, b);
}
static esp_err_t recv_post(httpd_req_t *req)
{
    if (!s_ready) { httpd_resp_set_status(req, "503 Service Unavailable"); return httpd_resp_sendstr(req, "{\"error\":\"lora not initialised\"}"); }
    int timeout_ms = 5000;
    char q[64] = { 0 };
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char v[16] = { 0 };
        if (httpd_query_key_value(q, "timeout_ms", v, sizeof(v)) == ESP_OK) timeout_ms = atoi(v);
    }
    if (timeout_ms < 100) timeout_ms = 100;
    if (timeout_ms > 60000) timeout_ms = 60000;
    uint8_t buf[255];
    size_t n = 0; int rssi = 0, snr = 0;
    esp_err_t e = nucleo_lora_recv(buf, sizeof(buf), timeout_ms, &n, &rssi, &snr);
    httpd_resp_set_type(req, "application/json");
    if (e == ESP_ERR_TIMEOUT) return httpd_resp_sendstr(req, "{\"timeout\":true}");
    if (e != ESP_OK) { httpd_resp_set_status(req, "500 Internal Server Error"); return httpd_resp_sendstr(req, "{\"error\":\"rx failed\"}"); }
    // reply as JSON with the payload hex + printable text
    char text[256];
    int ti = 0;
    for (size_t i = 0; i < n && ti < (int)sizeof(text) - 7; i++) {
        uint8_t c = buf[i];
        ti += snprintf(text + ti, sizeof(text) - ti, (c >= 32 && c < 127 && c != '"' && c != '\\') ? "%c" : "\\u%04x", c);
    }
    text[ti] = 0;
    char *body = malloc(n * 6 + 256);
    if (!body) return httpd_resp_sendstr(req, "{\"error\":\"oom\"}");
    snprintf(body, n * 6 + 256,
        "{\"len\":%u,\"rssi\":%d,\"snr\":%.1f,\"text\":\"%s\",\"hex\":\"", (unsigned)n, rssi, snr / 10.0, text);
    size_t o = strlen(body);
    for (size_t i = 0; i < n; i++) o += (size_t)snprintf(body + o, n * 6 + 256 - o, "%02x", buf[i]);
    snprintf(body + o, n * 6 + 256 - o, "\"}");
    esp_err_t r = httpd_resp_sendstr(req, body);
    free(body);
    return r;
}

static esp_err_t config_post(httpd_req_t *req)
{
    if (!s_ready) { httpd_resp_set_status(req, "503 Service Unavailable"); return httpd_resp_sendstr(req, "{\"error\":\"lora not initialised\"}"); }
    if (req->content_len <= 0 || req->content_len > 512) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"json body required\"}");
    }
    char body[513];
    int got = 0;
    while (got < req->content_len) {
        int r = httpd_req_recv(req, body + got, (size_t)(req->content_len - got));
        if (r <= 0) break;
        got += r;
    }
    body[got] = 0;
    cJSON *j = cJSON_Parse(body);
    if (!j) { httpd_resp_set_status(req, "400 Bad Request"); return httpd_resp_sendstr(req, "{\"error\":\"bad json\"}"); }
    nucleo_lora_cfg_t nc;
    nucleo_lora_cfg_get(&nc);
    cJSON *v;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "freq_mhz"))) nc.freq_mhz = (float)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "sf"))) nc.sf = (int)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "bw_khz"))) nc.bw_khz = (int)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "cr"))) nc.cr = (int)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "power_dbm"))) nc.power_dbm = (int)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "sync_word"))) nc.sync_word = (int)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "preamble"))) nc.preamble = (int)v->valuedouble;
    cJSON_Delete(j);
    esp_err_t e = nucleo_lora_reconfigure(&nc);
    httpd_resp_set_type(req, "application/json");
    if (e != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        char b[48]; snprintf(b, sizeof(b), "{\"error\":\"apply failed %d\"}", (int)e);
        return httpd_resp_sendstr(req, b);
    }
    nucleo_lora_cfg_get(&nc);
    bool g = true; float f; int pw, sf, bw, cr, sy, pre;
    nucleo_prefs_load_cap(&g, &f, &pw, &sf, &bw, &cr, &sy, &pre);
    nucleo_prefs_save_cap(g, nc.freq_mhz, nc.power_dbm, nc.sf, nc.bw_khz, nc.cr, nc.sync_word, nc.preamble);
    char b[192];
    snprintf(b, sizeof(b), "{\"ok\":true,\"freq_mhz\":%.1f,\"sf\":%d,\"bw_khz\":%d,\"cr\":%d,\"power_dbm\":%d,\"sync_word\":%d,\"preamble\":%d,\"saved\":true}",
             (double)nc.freq_mhz, nc.sf, nc.bw_khz, nc.cr, nc.power_dbm, nc.sync_word, nc.preamble);
    return httpd_resp_sendstr(req, b);
}

esp_err_t nucleo_lora_register(httpd_handle_t server)
{
    httpd_uri_t routes[] = {
        { .uri = "/api/lora/status", .method = HTTP_GET,  .handler = status_get },
        { .uri = "/api/lora/send",   .method = HTTP_POST, .handler = send_post },
        { .uri = "/api/lora/recv",   .method = HTTP_POST, .handler = recv_post },
        { .uri = "/api/lora/config", .method = HTTP_POST, .handler = config_post },
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++)
        httpd_register_uri_handler(server, &routes[i]);
    return ESP_OK;
}
