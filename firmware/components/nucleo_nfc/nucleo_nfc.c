// nucleo_nfc — ST25R3916 (Cap CC1101 & NFC U219) NFC-A initiator. See the header.
// Register/command values and the init + polling sequences follow the ST25R3916
// datasheet as exercised by M5Stack's M5Unit-NFC library (MIT): identity check,
// defensive stop, SetDefault, test-access protection command, IO/TX/AAT/field-
// detector configuration, oscillator enable + regulator adjust, NFC-A mode and
// receiver configuration, then field-on. Space-B analog refinements
// (overshoot/undershoot/correlator/EMD suppression) are deliberately omitted in
// this first version (chip defaults are used); everything else is programmed.
#include "nucleo_nfc.h"
#include "nucleo_board.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "nucleo_nfc";

#define PIN_CS 6
#define PIN_IRQ 4

// registers (main space)
#define REG_IO_CONF1 0x00
#define REG_IO_CONF2 0x01
#define REG_OP_CTRL  0x02
#define REG_MODE_DEF 0x03
#define REG_BITRATE_DEF 0x04
#define REG_ISO_A_SETTINGS 0x05
#define REG_NFCIP1_PT_DEF 0x08
#define REG_AUX_DEF 0x0A
#define REG_RX_CONF1 0x0B
#define REG_RX_CONF2 0x0C
#define REG_RX_CONF3 0x0D
#define REG_RX_CONF4 0x0E
#define REG_NRT1 0x10
#define REG_NRT2 0x11
#define REG_TIMER_EMV 0x12
#define REG_MASK_MAIN 0x16
#define REG_MASK_TIMER 0x17
#define REG_MASK_ERROR 0x18
#define REG_MASK_PASSIVE 0x19
#define REG_MAIN_IRQ 0x1A
#define REG_TIMER_IRQ 0x1B
#define REG_ERROR_IRQ 0x1C
#define REG_PASSIVE_IRQ 0x1D
#define REG_FIFO_STATUS1 0x1E
#define REG_COLLISION 0x20
#define REG_NTX1 0x22
#define REG_NTX2 0x23
#define REG_ANT_TUNE1 0x26
#define REG_ANT_TUNE2 0x27
#define REG_TX_DRIVER 0x28
#define REG_PT_MODULATION 0x29
#define REG_EFD_ACT_THRESH 0x2A
#define REG_EFD_DEACT_THRESH 0x2B
#define REG_AUX_DISPLAY 0x31
#define REG_IC_IDENTITY 0x3F
// direct commands
#define CMD_SET_DEFAULT     0xC1
#define CMD_STOP_ALL        0xC2
#define CMD_TRANSMIT_CRC    0xC4
#define CMD_TRANSMIT_NOCRC  0xC5
#define CMD_TRANSMIT_REQA   0xC6
#define CMD_TRANSMIT_WUPA   0xC7
#define CMD_INITIAL_FIELD_ON 0xC8
#define CMD_RESET_RX_GAIN   0xD5
#define CMD_ADJUST_REGS     0xD6
#define CMD_CLEAR_FIFO      0xDB
#define CMD_TEST_ACCESS     0xFC
// op control bits
#define OP_EN 0x80
#define OP_RX_EN 0x40
#define OP_TX_EN 0x08
#define OP_WU 0x04
// main interrupt bits (REG_MAIN_IRQ)
#define I_OSC 0x80
#define I_WL  0x40
#define I_RXS 0x20
#define I_RXE 0x10
#define I_TXE 0x08
#define I_COL 0x04

static spi_device_handle_t s_spi;
static bool s_ready;
static bool s_field_on;
static SemaphoreHandle_t s_lock;

// ---- SPI transport (mode 1, CS=G6, shared SPI2 bus) ------------------------------------------
static esp_err_t add_device(spi_device_handle_t *out)
{
    spi_device_interface_config_t dc;
    memset(&dc, 0, sizeof(dc));
    dc.clock_speed_hz = 10000000;
    dc.mode = 1;
    dc.spics_io_num = PIN_CS;
    dc.queue_size = 4;
    esp_err_t e = spi_bus_add_device(NUCLEO_SD_SPI_HOST, &dc, out);
    if (e == ESP_ERR_INVALID_STATE) {
        spi_bus_config_t bus;
        memset(&bus, 0, sizeof(bus));
        bus.mosi_io_num = NUCLEO_SD_PIN_MOSI; bus.miso_io_num = NUCLEO_SD_PIN_MISO;
        bus.sclk_io_num = NUCLEO_SD_PIN_SCLK; bus.quadwp_io_num = -1; bus.quadhd_io_num = -1;
        bus.max_transfer_sz = 4000;
        if (spi_bus_initialize(NUCLEO_SD_SPI_HOST, &bus, SPI_DMA_CH_AUTO) == ESP_OK)
            e = spi_bus_add_device(NUCLEO_SD_SPI_HOST, &dc, out);
    }
    return e;
}
static void xfer(spi_device_handle_t h, const uint8_t *tx, int n, uint8_t *rx)
{
    uint8_t rbuf[80];
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (size_t)n * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx ? rx : rbuf;
    spi_device_polling_transmit(h, &t);
}
static uint8_t rd8(spi_device_handle_t h, uint8_t reg)
{
    uint8_t tx[3] = { (uint8_t)(0x40 | (reg & 0x3F)), 0, 0 };
    uint8_t rx[3] = { 0, 0, 0 };
    xfer(h, tx, 2, rx);
    return rx[1];
}
static void wr8(spi_device_handle_t h, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val };
    xfer(h, tx, 2, NULL);
}
static void wr_burst(spi_device_handle_t h, uint8_t first_byte, const uint8_t *data, int n)
{
    uint8_t tx[72];
    tx[0] = first_byte;
    memcpy(tx + 1, data, (size_t)n);
    xfer(h, tx, n + 1, NULL);
}
static uint16_t rd16pair(spi_device_handle_t h, uint8_t reg)   // (second_reg<<8)|first_reg
{
    uint8_t tx[3] = { (uint8_t)(0x40 | (reg & 0x3F)), 0, 0 };
    uint8_t rx[3] = { 0, 0, 0 };
    xfer(h, tx, 3, rx);
    return (uint16_t)((rx[2] << 8) | rx[1]);
}
static void rmw(spi_device_handle_t h, uint8_t reg, uint8_t set_bits, uint8_t clear_bits)
{
    uint8_t v = rd8(h, reg);
    wr8(h, reg, (uint8_t)((v | set_bits) & ~clear_bits));
}
static void direct(spi_device_handle_t h, uint8_t cmd, const uint8_t *data, int n)
{
    wr_burst(h, cmd, data, n);
}
static void fifo_write(spi_device_handle_t h, const uint8_t *data, int n)
{
    wr_burst(h, 0x80, data, n);   // OP_LOAD_FIFO
}
static void fifo_read(spi_device_handle_t h, uint8_t *data, int n)
{
    uint8_t tx[72];
    uint8_t rx[73];
    memset(tx, 0, sizeof(tx));
    memset(rx, 0, sizeof(rx));
    tx[0] = 0x9F;   // OP_READ_FIFO
    xfer(h, tx, n + 1, rx);
    memcpy(data, rx + 1, (size_t)n);
}
// interrupt status: error reg first (reading main clears it), then main+timer, then passive
static uint32_t read_irqs(spi_device_handle_t h)
{
    uint8_t err = rd8(h, REG_ERROR_IRQ);
    uint16_t main16 = rd16pair(h, REG_MAIN_IRQ);       // (timer<<8)|main
    uint8_t pass = rd8(h, REG_PASSIVE_IRQ);
    return ((uint32_t)(main16 & 0xFF) << 24) | ((uint32_t)(main16 >> 8) << 16) |
           ((uint32_t)err << 8) | pass;
}
static void clear_irqs(spi_device_handle_t h) { (void)read_irqs(h); }
static uint32_t wait_irqs(spi_device_handle_t h, uint32_t mask32, int timeout_ms)
{
    uint32_t acc = 0;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) / 1000 < timeout_ms) {
        acc |= read_irqs(h);
        if (acc & mask32) return acc;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return acc;
}
static void mask_all_unmasked(spi_device_handle_t h)
{
    wr8(h, REG_MASK_MAIN, 0x00);
    wr8(h, REG_MASK_TIMER, 0x00);
    wr8(h, REG_MASK_ERROR, 0x00);
    wr8(h, REG_MASK_PASSIVE, 0x00);
}
static void fifo_size(spi_device_handle_t h, int *bytes, int *bits)
{
    uint16_t s = rd16pair(h, REG_FIFO_STATUS1);
    *bytes = (s >> 8) | ((s & 0x00C0) << 2);
    *bits = (s >> 1) & 0x07;
}
static void write_fwt(spi_device_handle_t h, int ms)
{
    uint8_t temv = rd8(h, REG_TIMER_EMV);
    bool step4096 = (temv & 0x01) != 0;
    uint64_t num = step4096 ? 4096ull * 1000000ull : 64ull * 1000000ull;
    uint64_t nrt = ((uint64_t)(uint32_t)ms * 1000ull * 13560000ull + num - 1) / num;
    if (nrt < 1) nrt = 1;
    if (nrt > 0xFFFF) nrt = 0xFFFF;
    wr8(h, REG_NRT1, (uint8_t)(nrt & 0xFF));
    wr8(h, REG_NRT2, (uint8_t)(nrt >> 8));
}
static void write_ntx(spi_device_handle_t h, int bytes, int bits)
{
    uint16_t v = (uint16_t)(((bytes & 0x1FF) << 3) | (bits & 0x07));
    wr8(h, REG_NTX1, (uint8_t)(v >> 8));
    wr8(h, REG_NTX2, (uint8_t)(v & 0xFF));
}

static bool read_identity(spi_device_handle_t h, uint8_t *type, uint8_t *rev)
{
    uint8_t v = rd8(h, REG_IC_IDENTITY);
    *type = (v >> 3) & 0x1F;
    *rev = v & 0x07;
    return *type == 0x05 && *rev != 0;
}

bool nucleo_nfc_probe(uint8_t *type_out, uint8_t *rev_out)
{
    bool own = false;
    spi_device_handle_t h = s_spi;
    if (!h) {
        if (add_device(&h) != ESP_OK) return false;
        own = true;
    }
    uint8_t type = 0, rev = 0;
    bool ok = false;
    for (int i = 0; i < 3 && !ok; i++) {
        ok = read_identity(h, &type, &rev);
        if (!ok) vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (ok) {   // second read must agree (guards against floating-bus garbage)
        uint8_t t2 = 0, r2 = 0;
        ok = read_identity(h, &t2, &r2) && t2 == type && r2 == rev;
    }
    if (own) spi_bus_remove_device(h);
    if (type_out) *type_out = type;
    if (rev_out) *rev_out = rev;
    return ok;
}

static bool enable_osc(spi_device_handle_t h)
{
    uint8_t v = rd8(h, REG_OP_CTRL);
    if (!(v & OP_EN)) {
        rmw(h, REG_MASK_MAIN, 0, I_OSC);       // unmask osc interrupt
        clear_irqs(h);
        rmw(h, REG_OP_CTRL, OP_EN, 0);
        uint32_t irq = wait_irqs(h, (uint32_t)I_OSC << 24, 50);
        rmw(h, REG_MASK_MAIN, I_OSC, 0);       // mask it again
        if (!(irq & ((uint32_t)I_OSC << 24))) {
            uint8_t aux = rd8(h, REG_AUX_DISPLAY);
            if (!(aux & 0x10)) return false;   // osc_ok fallback
        }
    }
    return (rd8(h, REG_AUX_DISPLAY) & 0x10) != 0;
}

esp_err_t nucleo_nfc_init(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (s_ready) return ESP_OK;
    gpio_config_t gi = { .pin_bit_mask = (1ULL << PIN_IRQ), .mode = GPIO_MODE_INPUT,
                         .pull_up_en = 0, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&gi);

    esp_err_t e = add_device(&s_spi);
    if (e != ESP_OK) return e;
    spi_device_handle_t h = s_spi;

    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t type = 0, rev = 0;
    bool ok = false;
    for (int i = 0; i < 5 && !ok; i++) {
        ok = read_identity(h, &type, &rev);
        if (!ok) vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!ok) { ESP_LOGW(TAG, "ST25R3916 not found (type 0x%02x rev %u)", type, rev); return ESP_ERR_NOT_FOUND; }

    direct(h, CMD_STOP_ALL, NULL, 0);
    rmw(h, REG_OP_CTRL, 0, OP_TX_EN | OP_RX_EN);
    vTaskDelay(pdMS_TO_TICKS(2));
    direct(h, CMD_SET_DEFAULT, NULL, 0);
    { const uint8_t prot[2] = { 0x04, 0x10 }; direct(h, CMD_TEST_ACCESS, prot, 2); }
    // IO configuration for SPI: reg1 = 0, reg2 = miso_pd1|miso_pd2|io_drv | sup_3v3
    wr8(h, REG_IO_CONF1, 0x00);
    wr8(h, REG_IO_CONF2, 0x9C);
    wr8(h, REG_TX_DRIVER, 0xD0);                    // AM modulation index 13 (library default)
    rmw(h, REG_IO_CONF1, 0x07, 0);                  // AAT: MCU_CLK disabled, no LF clock
    rmw(h, REG_IO_CONF2, 0x20, 0);                  // AAT D/A enable
    wr8(h, REG_EFD_ACT_THRESH, 0x13);
    wr8(h, REG_EFD_DEACT_THRESH, 0x02);
    rmw(h, REG_NFCIP1_PT_DEF, 0x05 << 4, 0xF0);     // FDT timing (target-mode regs, harmless)
    wr8(h, REG_PT_MODULATION, 0x5F);
    wr8(h, REG_ANT_TUNE1, 0x82);
    wr8(h, REG_ANT_TUNE2, 0x82);
    rmw(h, REG_OP_CTRL, 0x03, 0);                   // external field detector automatic
    direct(h, CMD_CLEAR_FIFO, NULL, 0);
    // mask all interrupts except error, clear pending, start oscillator
    wr8(h, REG_MASK_MAIN, 0xFF);
    wr8(h, REG_MASK_TIMER, 0xFF);
    wr8(h, REG_MASK_ERROR, 0x00);
    wr8(h, REG_MASK_PASSIVE, 0xFF);
    clear_irqs(h);
    if (!enable_osc(h)) { ESP_LOGW(TAG, "oscillator did not start"); return ESP_ERR_TIMEOUT; }
    mask_all_unmasked(h);
    direct(h, CMD_ADJUST_REGS, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(5));

    // --- configure NFC-A initiator ---
    direct(h, CMD_STOP_ALL, NULL, 0);
    rmw(h, REG_OP_CTRL, 0, OP_WU);
    wr8(h, REG_MODE_DEF, 0x09);        // ISO14443A initiator + auto AR8
    wr8(h, REG_BITRATE_DEF, 0x00);     // 106 kbit/s both ways
    wr8(h, REG_ISO_A_SETTINGS, 0x00);  // standard parity/CRC
    rmw(h, REG_AUX_DEF, 0, 0x04);      // correlator enabled (clear dis_corr)
    wr8(h, REG_RX_CONF1, 0x08);        // z_600k
    wr8(h, REG_RX_CONF2, 0x2D);        // sqm dyn + AGC on, AGC during whole RX, ratio 1:6
    wr8(h, REG_RX_CONF3, 0xD8);        // receiver gain (stability setting)
    wr8(h, REG_RX_CONF4, 0x22);
    direct(h, CMD_RESET_RX_GAIN, NULL, 0);
    mask_all_unmasked(h);
    direct(h, CMD_INITIAL_FIELD_ON, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    rmw(h, REG_OP_CTRL, OP_TX_EN | OP_RX_EN, 0);
    s_field_on = true;

    s_ready = true;
    ESP_LOGI(TAG, "ST25R3916 ready (type %u rev %u)", type, rev);
    return ESP_OK;
}

bool nucleo_nfc_present(void) { return s_ready; }

void nucleo_nfc_field_off(void)
{
    if (!s_ready) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2000)) != pdTRUE) return;
    direct(s_spi, CMD_STOP_ALL, NULL, 0);
    rmw(s_spi, REG_OP_CTRL, 0, OP_TX_EN | OP_RX_EN);
    s_field_on = false;
    xSemaphoreGive(s_lock);
}

void nucleo_nfc_set_field(bool on)
{
    if (!s_ready) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2000)) != pdTRUE) return;
    if (on) {
        direct(s_spi, CMD_INITIAL_FIELD_ON, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(5));
        rmw(s_spi, REG_OP_CTRL, OP_TX_EN | OP_RX_EN, 0);
        s_field_on = true;
    } else {
        direct(s_spi, CMD_STOP_ALL, NULL, 0);
        rmw(s_spi, REG_OP_CTRL, 0, OP_TX_EN | OP_RX_EN);
        s_field_on = false;
    }
    xSemaphoreGive(s_lock);
}

bool nucleo_nfc_field_on(void) { return s_field_on; }

// ---- NFC-A transactions --------------------------------------------------------------------------
static bool xfer_crc(spi_device_handle_t h, const uint8_t *tx, int len, int timeout_ms)
{
    write_fwt(h, timeout_ms);
    wr8(h, REG_ISO_A_SETTINGS, 0x00);
    rmw(h, REG_AUX_DEF, 0, 0x80);   // no_crc_rx off
    clear_irqs(h);
    direct(h, CMD_CLEAR_FIFO, NULL, 0);
    fifo_write(h, tx, len);
    write_ntx(h, len, 0);
    direct(h, CMD_TRANSMIT_CRC, NULL, 0);
    return true;
}
static bool wait_fifo(spi_device_handle_t h, int min_bytes, int timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) / 1000 < timeout_ms) {
        int b, bits;
        fifo_size(h, &b, &bits);
        if (b >= min_bytes) return true;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

static esp_err_t request_atqa(spi_device_handle_t h, bool wakeup, uint16_t *atqa_out)
{
    write_fwt(h, 150);
    wr8(h, REG_ISO_A_SETTINGS, 0x01);   // anticollision mode
    rmw(h, REG_AUX_DEF, 0x80, 0);       // no_crc_rx on (ATQA has no CRC)
    clear_irqs(h);
    direct(h, CMD_CLEAR_FIFO, NULL, 0);
    direct(h, wakeup ? CMD_TRANSMIT_WUPA : CMD_TRANSMIT_REQA, NULL, 0);
    uint32_t mask = ((uint32_t)I_RXE << 24) | ((uint32_t)I_RXS << 24) | ((uint32_t)I_COL << 24);
    uint32_t irq = wait_irqs(h, mask, 150);
    if (!(irq & ((uint32_t)I_RXE << 24)) && (irq & ((uint32_t)I_RXS << 24))) {
        int64_t t0 = esp_timer_get_time();
        bool filled = false;
        while ((esp_timer_get_time() - t0) / 1000 < 150) {
            int b, bits;
            fifo_size(h, &b, &bits);
            if (b >= 2) { filled = true; break; }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (filled) irq |= (uint32_t)I_RXE << 24;
    }
    if (!(irq & ((uint32_t)I_RXE << 24))) return ESP_ERR_TIMEOUT;
    uint8_t rbuf[2] = { 0, 0 };
    fifo_read(h, rbuf, 2);
    *atqa_out = (uint16_t)((rbuf[1] << 8) | rbuf[0]);
    return ESP_OK;
}

esp_err_t nucleo_nfc_poll_tag(nucleo_nfc_tag_t *out, bool wakeup)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (!out) return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    spi_device_handle_t h = s_spi;
    // field on guard: re-assert if a previous stop turned it off
    if (!(rd8(h, REG_OP_CTRL) & (OP_TX_EN | OP_RX_EN))) {
        direct(h, CMD_INITIAL_FIELD_ON, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(5));
        rmw(h, REG_OP_CTRL, OP_TX_EN | OP_RX_EN, 0);
    }
    memset(out, 0, sizeof(*out));
    uint16_t atqa = 0;
    esp_err_t e = request_atqa(h, wakeup, &atqa);
    if (e != ESP_OK && !wakeup) e = request_atqa(h, true, &atqa);   // REQA miss -> WUPA
    if (e != ESP_OK) { xSemaphoreGive(s_lock); return ESP_ERR_NOT_FOUND; }
    out->atqa = atqa;

    uint8_t uid[10];
    int ulen = 0;
    uint8_t sak = 0;
    for (int level = 1; level <= 3; level++) {
        write_fwt(h, 100);
        wr8(h, REG_ISO_A_SETTINGS, 0x01);
        rmw(h, REG_AUX_DEF, 0, 0x80);
        uint8_t frame[2] = { (uint8_t)(0x91 + level * 2), 0x20 };
        clear_irqs(h);
        direct(h, CMD_CLEAR_FIFO, NULL, 0);
        fifo_write(h, frame, 2);
        write_ntx(h, 2, 0);
        direct(h, CMD_TRANSMIT_NOCRC, NULL, 0);
        uint32_t mask = ((uint32_t)I_RXE << 24) | ((uint32_t)I_COL << 24);
        uint32_t irq = wait_irqs(h, mask, 100);
        bool coll = (irq & ((uint32_t)I_COL << 24)) != 0;
        int fb, fbits;
        fifo_size(h, &fb, &fbits);
        if (fb < 5) {
            if (coll) {
                uint8_t avail[5] = { 0 };
                if (fb > 0) fifo_read(h, avail, fb < 5 ? fb : 5);
                memcpy(out->uid, avail, (size_t)(fb < 10 ? fb : 10));
                out->uid_len = (uint8_t)fb;
                out->collision = true;
                xSemaphoreGive(s_lock);
                return ESP_OK;
            }
            xSemaphoreGive(s_lock);
            return ESP_ERR_TIMEOUT;
        }
        uint8_t resp[5];
        fifo_read(h, resp, 5);
        uint8_t bcc = (uint8_t)(resp[0] ^ resp[1] ^ resp[2] ^ resp[3]);
        if (bcc != resp[4] && !coll) { xSemaphoreGive(s_lock); return ESP_ERR_INVALID_RESPONSE; }
        bool cascade = (resp[0] == 0x88);
        if (cascade) {
            memcpy(uid + ulen, resp + 1, 3);
            ulen += 3;
        } else {
            memcpy(uid + ulen, resp, 4);
            ulen += 4;
        }
        if (coll && !cascade) out->collision = true;
        // SELECT: SELn + 0x70 + CLn (cascade tag included when present) + BCC, with CRC
        uint8_t sel_frame[9];
        int sf_len = 2;
        sel_frame[0] = (uint8_t)(0x91 + level * 2);
        sel_frame[1] = 0x70;
        if (cascade) {
            sel_frame[sf_len++] = 0x88;
            memcpy(sel_frame + sf_len, resp + 1, 3);
            sf_len += 3;
        } else {
            memcpy(sel_frame + sf_len, resp, 4);
            sf_len += 4;
        }
        sel_frame[sf_len++] = resp[4];
        xfer_crc(h, sel_frame, sf_len, 100);
        if (!wait_fifo(h, 1, 150)) { xSemaphoreGive(s_lock); return ESP_ERR_TIMEOUT; }
        uint8_t sakb = 0;
        fifo_read(h, &sakb, 1);
        sak = sakb;
        if (!(sak & 0x04)) break;   // UID complete
        if (level == 3) break;
    }
    memcpy(out->uid, uid, (size_t)(ulen < 10 ? ulen : 10));
    out->uid_len = (uint8_t)(ulen < 10 ? ulen : 10);
    out->sak = sak;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_nfc_mifare_read(uint8_t block, const nucleo_nfc_tag_t *tag, uint8_t out16[16])
{
    if (!s_ready || !tag || !out16) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    spi_device_handle_t h = s_spi;
    esp_err_t result = ESP_ERR_TIMEOUT;
    static const uint8_t KEYS[3][6] = {
        { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF },   // A factory
        { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5 },   // A demo
        { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF },   // B factory
    };
    static const uint8_t KTYP[3] = { 0x60, 0x60, 0x61 };
    for (int k = 0; k < 3 && result != ESP_OK; k++) {
        uint8_t frame[16];
        int fl = 0;
        frame[fl++] = KTYP[k];
        frame[fl++] = block;
        memcpy(frame + fl, KEYS[k], 6);
        fl += 6;
        memcpy(frame + fl, tag->uid, tag->uid_len);
        fl += tag->uid_len;
        xfer_crc(h, frame, fl, 300);
        if (!wait_fifo(h, 1, 300)) continue;
        uint8_t ack = 0;
        fifo_read(h, &ack, 1);
        if (((ack & 0x0F) != 0x0A) && (((ack >> 4) & 0x0F) != 0x0A)) continue;   // ACK nibble 0xA
        uint8_t rd[2] = { 0x30, block };
        xfer_crc(h, rd, 2, 300);
        if (!wait_fifo(h, 16, 300)) continue;
        fifo_read(h, out16, 16);
        result = ESP_OK;
    }
    xSemaphoreGive(s_lock);
    return result;
}
