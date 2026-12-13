// nucleo_cc1101 — CC1101 on the Cap CC1101 & NFC (U219). See the header for wiring.
// Register programming follows the TI CC1101 datasheet formulas, cross-checked
// against RadioLib's CC1101 implementation (same exp/man tables and PA table).
#include "nucleo_cc1101.h"
#include "nucleo_board.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "nucleo_cc1101";

#define PIN_CS   5
#define PIN_GDO0 15
#define PIN_RFSW0 13

// strobes
#define ST_SRES  0x30
#define ST_FSTXON 0x31
#define ST_SRX   0x34
#define ST_STX   0x35
#define ST_SIDLE 0x36
#define ST_SFRX  0x3A
#define ST_SFTX  0x3B
#define ST_SNOP  0x3D
// registers
#define REG_IOCFG2 0x00
#define REG_IOCFG1 0x01
#define REG_IOCFG0 0x02
#define REG_FIFOTHR 0x03
#define REG_SYNC1  0x04
#define REG_SYNC0  0x05
#define REG_PKTLEN 0x06
#define REG_PKTCTRL1 0x07
#define REG_PKTCTRL0 0x08
#define REG_FREQ2  0x0D
#define REG_FREQ1  0x0E
#define REG_FREQ0  0x0F
#define REG_MDMCFG4 0x10
#define REG_MDMCFG3 0x11
#define REG_MDMCFG2 0x12
#define REG_MDMCFG1 0x13
#define REG_MDMCFG0 0x14
#define REG_DEVIATN 0x15
#define REG_MCSM0  0x18
#define REG_PARTNUM 0x30
#define REG_VERSION 0x31
#define REG_RSSI   0x34
#define REG_MARCSTATE 0x35
#define REG_TXBYTES 0x3A
#define REG_RXBYTES 0x3B
#define REG_PATABLE 0x3E
#define REG_FIFO   0x3F

static spi_device_handle_t s_spi;
static nucleo_cc1101_cfg_t s_cfg;
static bool s_ready;
static SemaphoreHandle_t s_lock;
static uint32_t s_tx_count, s_rx_count;

void nucleo_cc1101_cfg_defaults(nucleo_cc1101_cfg_t *cfg)
{
    cfg->freq_mhz = 433.92f; cfg->baud = 2400; cfg->deviation_hz = 25400;
    cfg->rx_bw_hz = 58000; cfg->power_dbm = 10; cfg->modulation = 0; cfg->preamble_bits = 16;
}
bool nucleo_cc1101_present(void) { return s_ready; }
void nucleo_cc1101_cfg_get(nucleo_cc1101_cfg_t *out) { if (out) *out = s_cfg; }
uint32_t nucleo_cc1101_tx_count(void) { return s_tx_count; }
uint32_t nucleo_cc1101_rx_count(void) { return s_rx_count; }

// ---- SPI plumbing (shared SPI2 bus with the SD; this device is CS=G5) --------------------------
static esp_err_t add_device(spi_device_handle_t *out)
{
    spi_device_interface_config_t dc;
    memset(&dc, 0, sizeof(dc));
    dc.clock_speed_hz = 4000000;
    dc.mode = 0;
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
// Wait until the chip says it is ready (status byte bit7 = 0) on MISO.
static bool wait_ready(spi_device_handle_t h, int timeout_ms)
{
    uint8_t tx = ST_SNOP, rx = 0xFF;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) / 1000 < timeout_ms) {
        spi_transaction_t t;
        memset(&t, 0, sizeof(t));
        t.length = 8;
        t.tx_buffer = &tx;
        t.rx_buffer = &rx;
        if (spi_device_polling_transmit(h, &t) == ESP_OK && !(rx & 0x80)) return true;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}
static void strobe(spi_device_handle_t h, uint8_t cmd)
{
    uint8_t rx;
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 8;
    t.tx_buffer = &cmd;
    t.rx_buffer = &rx;
    spi_device_polling_transmit(h, &t);
}
static uint8_t reg_read(spi_device_handle_t h, uint8_t reg)
{
    bool status_reg = (reg > 0x2E && reg < 0x3E);
    uint8_t tx[2] = { (uint8_t)(0x80 | (status_reg ? 0x40 : 0) | reg), 0x00 };
    uint8_t rx[2] = { 0, 0 };
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 16;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    spi_device_polling_transmit(h, &t);
    return rx[1];
}
static void reg_write(spi_device_handle_t h, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val };
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 16;
    t.tx_buffer = tx;
    spi_device_polling_transmit(h, &t);
}
static void reg_rmw(spi_device_handle_t h, uint8_t reg, uint8_t set_bits, uint8_t clear_bits)
{
    uint8_t v = reg_read(h, reg);
    reg_write(h, reg, (uint8_t)((v | set_bits) & ~clear_bits));
}
static void fifo_write(spi_device_handle_t h, const uint8_t *data, int n)
{
    uint8_t tx[70];
    tx[0] = 0x40 | REG_FIFO;   // burst write to FIFO
    memcpy(tx + 1, data, (size_t)n);
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (size_t)(n + 1) * 8;
    t.tx_buffer = tx;
    spi_device_polling_transmit(h, &t);
}
static void fifo_read(spi_device_handle_t h, uint8_t *data, int n)
{
    uint8_t tx[70];
    uint8_t rx[71];
    memset(tx, 0, sizeof(tx));
    tx[0] = 0xC0 | REG_FIFO;   // burst read from FIFO (status-access burst bit)
    memset(rx, 0, sizeof(rx));
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (size_t)(n + 1) * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    spi_device_polling_transmit(h, &t);
    memcpy(data, rx + 1, (size_t)n);
}

bool nucleo_cc1101_probe(uint8_t *version_out)
{
    spi_device_handle_t h = NULL;
    if (add_device(&h) != ESP_OK) return false;
    wait_ready(h, 100);
    uint8_t ver = reg_read(h, REG_VERSION);
    uint8_t part = reg_read(h, REG_PARTNUM);
    // MARCSTATE must read IDLE (0x01) after SIDLE. This is what stops an SX1262
    // (LoRa cap, same CS pin) from masquerading as a CC1101: its invalid-opcode
    // status byte is 0x14, whose low 5 bits are 0x14, not 0x01.
    strobe(h, ST_SIDLE);
    vTaskDelay(pdMS_TO_TICKS(2));
    uint8_t marc = reg_read(h, REG_MARCSTATE) & 0x1F;
    spi_bus_remove_device(h);
    if (version_out) *version_out = ver;
    bool ok = (ver == 0x14 || ver == 0x04 || ver == 0x17 || ver == 0x03) && part == 0x00 && marc == 0x01;
    return ok;
}

// ---- modem math (TI datasheet formulas, same as RadioLib) --------------------------------------
static void get_exp_mant(uint32_t target, uint32_t mant_offset, uint32_t div_exp, uint8_t exp_max,
                         uint8_t *exp, uint8_t *mant)
{
    float origin = (mant_offset * 26000000.0f) / (float)(1u << div_exp);
    for (int8_t e = exp_max; e >= 0; e--) {
        float start = (float)(1u << e) * origin;
        if ((float)target >= start) {
            *exp = (uint8_t)e;
            *mant = (uint8_t)(((float)target - start) / (start / (float)mant_offset));
            return;
        }
    }
    *exp = 0; *mant = 0;
}
static void set_freq_regs(float mhz)
{
    uint32_t f_hz = (uint32_t)(mhz * 1000000.0f + 0.5f);
    uint32_t frf = (uint32_t)(((uint64_t)f_hz << 16) / 26000000ULL);
    reg_write(s_spi, REG_FREQ2, (uint8_t)(frf >> 16));
    reg_write(s_spi, REG_FREQ1, (uint8_t)(frf >> 8));
    reg_write(s_spi, REG_FREQ0, (uint8_t)frf);
}
static int band_index(float mhz)   // PA table column: 315 / 434 / 868 / 915
{
    if (mhz < 374.0f) return 0;
    if (mhz < 650.5f) return 1;
    if (mhz < 891.5f) return 2;
    return 3;
}
static void apply_power(void)
{
    static const int8_t allowed[8] = { -30, -20, -15, -10, 0, 5, 7, 10 };
    static const uint8_t pa[8][4] = { {0x12,0x12,0x03,0x03}, {0x0D,0x0E,0x0F,0x0E},
                                      {0x1C,0x1D,0x1E,0x1E}, {0x34,0x34,0x27,0x27},
                                      {0x51,0x60,0x50,0x8E}, {0x85,0x84,0x81,0xCD},
                                      {0xCB,0xC8,0xCB,0xC7}, {0xC2,0xC0,0xC2,0xC0} };
    int f = band_index(s_cfg.freq_mhz);
    uint8_t raw = pa[7][f];
    for (int i = 0; i < 8; i++) if (s_cfg.power_dbm == allowed[i]) { raw = pa[i][f]; break; }
    reg_write(s_spi, REG_PATABLE, raw);
}
static void set_band_switches(void)
{
    int b = band_index(s_cfg.freq_mhz);
    bool sw0 = (b != 0);          // 315MHz -> SW0 low
    bool sw1 = (b != 1);          // 433MHz -> SW1 low
    gpio_set_level(PIN_RFSW0, sw0 ? 1 : 0);
    // RF_SW1 is the GDO2 pin: HW_TO_0 function, inverted when the switch must sit high.
    reg_write(s_spi, REG_IOCFG2, (uint8_t)(0x2F | (sw1 ? 0x40 : 0x00)));
}
static void idle(void) { strobe(s_spi, ST_SIDLE); }

static void apply_bitrate(int baud)
{
    uint8_t e, m;
    get_exp_mant((uint32_t)baud, 256, 28, 14, &e, &m);
    reg_rmw(s_spi, REG_MDMCFG4, e, 0x0F);
    reg_write(s_spi, REG_MDMCFG3, m);
}
static void apply_rx_bw(int hz)
{
    static const uint32_t bw_avg[15] = { 63000,74500,91500,109000,125500,148500,182500,217500,
                                        251500,297500,365500,435000,502500,595000,731000 };
    uint8_t be = 0, bm = 0;
    for (int i = 0; i < 15; i++)
        if ((uint32_t)hz < bw_avg[i]) { be = 3 - i/4; bm = 3 - i%4; break; }
    reg_rmw(s_spi, REG_MDMCFG4, (uint8_t)((be << 6) | (bm << 4)), 0xF0);
}
static void apply_deviation(int hz)
{
    uint8_t e, m;
    get_exp_mant((uint32_t)hz, 8, 17, 7, &e, &m);
    reg_rmw(s_spi, REG_DEVIATN, (uint8_t)((e << 4) | m), 0x7F);
}
static const struct { int bits; uint8_t v; } PRE_TBL[] = {
    {16,0},{24,1},{32,2},{48,3},{64,4},{96,5},{128,6},{192,7}
};
static void apply_preamble(int bits)
{
    uint8_t v = 0;
    for (size_t i = 0; i < sizeof(PRE_TBL)/sizeof(PRE_TBL[0]); i++)
        if (PRE_TBL[i].bits == bits) v = PRE_TBL[i].v;
    reg_rmw(s_spi, REG_MDMCFG1, (uint8_t)(v << 4), 0x70);
    int pqt = (bits - 4) / 4;
    if (pqt < 0) pqt = 0;
    if (pqt > 7) pqt = 7;
    reg_rmw(s_spi, REG_PKTCTRL1, (uint8_t)(pqt << 5), 0xE0);
}

esp_err_t nucleo_cc1101_init(const nucleo_cc1101_cfg_t *cfg)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (s_ready) return ESP_OK;
    nucleo_cc1101_cfg_defaults(&s_cfg);
    if (cfg) s_cfg = *cfg;

    gpio_config_t gi = { .pin_bit_mask = (1ULL << PIN_GDO0), .mode = GPIO_MODE_INPUT,
                         .pull_up_en = 0, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&gi);
    gpio_config_t go = { .pin_bit_mask = (1ULL << PIN_RFSW0), .mode = GPIO_MODE_OUTPUT,
                         .pull_up_en = 0, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&go);
    gpio_set_level(PIN_RFSW0, 1);

    esp_err_t e = add_device(&s_spi);
    if (e != ESP_OK) return e;
    strobe(s_spi, ST_SRES);
    if (!wait_ready(s_spi, 500)) { ESP_LOGW(TAG, "CC1101 not ready after reset"); return ESP_ERR_NOT_FOUND; }
    uint8_t ver = reg_read(s_spi, REG_VERSION);
    uint8_t part = reg_read(s_spi, REG_PARTNUM);
    if (!((ver == 0x14 || ver == 0x04 || ver == 0x17 || ver == 0x03) && part == 0x00)) {
        ESP_LOGW(TAG, "no CC1101 (ver 0x%02x part 0x%02x)", ver, part);
        return ESP_ERR_NOT_FOUND;
    }
    strobe(s_spi, ST_SIDLE);
    vTaskDelay(pdMS_TO_TICKS(10));
    // autocal on idle->rx/tx transitions, pin control off (MCSM0 bits[5:4]=01, bit1=0)
    reg_rmw(s_spi, REG_MCSM0, 0x10, 0x32);
    reg_write(s_spi, REG_IOCFG0, 0x2E);   // GDO0 Hi-Z until RX starts
    reg_write(s_spi, REG_IOCFG2, 0x2E);   // GDO2 Hi-Z until band is set below
    // packet mode: variable length, CRC on, appended RSSI+LQI/CRC status bytes
    int pqt = (s_cfg.preamble_bits - 4) / 4;
    if (pqt < 0) pqt = 0;
    if (pqt > 7) pqt = 7;
    reg_write(s_spi, REG_PKTCTRL1, (uint8_t)((pqt << 5) | 0x04));
    reg_write(s_spi, REG_PKTCTRL0, 0x05);
    reg_write(s_spi, REG_SYNC1, 0x12);
    reg_write(s_spi, REG_SYNC0, 0xAD);
    reg_write(s_spi, REG_PKTLEN, 0xFF);
    // modulation: sync word 16/16, no Manchester, 2-FSK or GFSK
    reg_write(s_spi, REG_MDMCFG2, (uint8_t)(0x02 | (s_cfg.modulation == 1 ? 0x10 : 0x00)));
    apply_preamble(s_cfg.preamble_bits);   // MDMCFG1 NUM_PREAMBLE + PKTCTRL1 quality threshold
    // frequency + modem rates (each setter idles the chip first, like RadioLib)
    idle(); set_freq_regs(s_cfg.freq_mhz);
    idle(); apply_power();
    uint8_t e8, m8;
    idle(); apply_bitrate(s_cfg.baud);
    idle(); apply_rx_bw(s_cfg.rx_bw_hz);
    idle(); apply_deviation(s_cfg.deviation_hz);
    strobe(s_spi, ST_SFRX);
    strobe(s_spi, ST_SFTX);
    set_band_switches();
    s_ready = true;
    ESP_LOGI(TAG, "CC1101 ready (ver 0x%02x): %.2f MHz %d baud dev %d %+d dBm %s",
             ver, (double)s_cfg.freq_mhz, s_cfg.baud, s_cfg.deviation_hz,
             s_cfg.power_dbm, s_cfg.modulation == 1 ? "GFSK" : "2-FSK");
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_freq(float freq_mhz)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    bool in_band = (freq_mhz >= 300 && freq_mhz <= 348) || (freq_mhz >= 387 && freq_mhz <= 464) ||
                   (freq_mhz >= 779 && freq_mhz <= 928);
    if (!in_band) return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.freq_mhz = freq_mhz;
    set_freq_regs(freq_mhz);
    apply_power();            // PA table depends on the band
    set_band_switches();
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_bitrate(int baud)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (baud < 25 || baud > 600000) return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.baud = baud;
    apply_bitrate(baud);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_power(int power_dbm)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    static const int allowed[8] = { -30, -20, -15, -10, 0, 5, 7, 10 };
    int snap = allowed[0], bd = 1000;
    for (int i = 0; i < 8; i++) { int dd = power_dbm - allowed[i]; if (dd < 0) dd = -dd; if (dd < bd) { bd = dd; snap = allowed[i]; } }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.power_dbm = snap;
    apply_power();
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_modulation(int modulation)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.modulation = (modulation == 1) ? 1 : 0;
    reg_write(s_spi, REG_MDMCFG2, (uint8_t)(0x02 | (s_cfg.modulation ? 0x10 : 0x00)));
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_deviation(int deviation_hz)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (deviation_hz < 1587) deviation_hz = 1587;
    if (deviation_hz > 380800) deviation_hz = 380800;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.deviation_hz = deviation_hz;
    apply_deviation(deviation_hz);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_rx_bw(int rx_bw_hz)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (rx_bw_hz < 58000) rx_bw_hz = 58000;
    if (rx_bw_hz > 812000) rx_bw_hz = 812000;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.rx_bw_hz = rx_bw_hz;
    apply_rx_bw(rx_bw_hz);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_set_preamble(int preamble_bits)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    bool valid = false;
    for (size_t i = 0; i < sizeof(PRE_TBL)/sizeof(PRE_TBL[0]); i++)
        if (PRE_TBL[i].bits == preamble_bits) valid = true;
    if (!valid) return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    s_cfg.preamble_bits = preamble_bits;
    apply_preamble(preamble_bits);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

void nucleo_cc1101_idle(void)
{
    if (s_ready) idle();
}

esp_err_t nucleo_cc1101_tx(const uint8_t *data, size_t len)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (!data || len == 0) return ESP_ERR_INVALID_ARG;
    if (len > 60) return ESP_ERR_INVALID_SIZE;   // one FIFO fill (64 incl. length byte)
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10000)) != pdTRUE) return ESP_ERR_TIMEOUT;

    idle();
    strobe(s_spi, ST_SFTX);
    uint8_t pkt[64];
    pkt[0] = (uint8_t)len;
    memcpy(pkt + 1, data, len);
    fifo_write(s_spi, pkt, (int)len + 1);
    set_band_switches();
    strobe(s_spi, ST_FSTXON);
    int64_t t0 = esp_timer_get_time();
    while ((reg_read(s_spi, REG_MARCSTATE) & 0x1F) != 0x12) {   // FSTXON: ready to transmit
        if ((esp_timer_get_time() - t0) / 1000 > 100) { idle(); xSemaphoreGive(s_lock); return ESP_ERR_TIMEOUT; }
    }
    strobe(s_spi, ST_STX);
    // airtime bound: (preamble + sync + len + CRC) bytes at the configured baud
    int64_t budget_ms = (int64_t)((len + 8) * 8 * 1000 / (s_cfg.baud > 0 ? s_cfg.baud : 2400)) + 1000;
    t0 = esp_timer_get_time();
    esp_err_t e = ESP_OK;
    while ((reg_read(s_spi, REG_MARCSTATE) & 0x1F) != 0x01) {   // back to IDLE when done
        if ((esp_timer_get_time() - t0) / 1000 > budget_ms) { e = ESP_ERR_TIMEOUT; break; }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    idle();
    strobe(s_spi, ST_SFTX);
    xSemaphoreGive(s_lock);
    if (e == ESP_OK) s_tx_count++;
    return e;
}

esp_err_t nucleo_cc1101_rx_start(void)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    idle();
    strobe(s_spi, ST_SFRX);
    reg_write(s_spi, REG_IOCFG0, 0x01);    // GDO0: RX FIFO full or packet end
    reg_write(s_spi, REG_FIFOTHR, 0x0F);   // RX threshold 64 (packet-end signal does the work)
    set_band_switches();
    strobe(s_spi, ST_SRX);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t nucleo_cc1101_rx_poll(uint8_t *buf, size_t cap, size_t *out_len,
                                int *rssi_dbx2, int *lqi, bool *crc_ok)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    uint8_t rxb = reg_read(s_spi, REG_RXBYTES) & 0x7F;
    if (!gpio_get_level(PIN_GDO0) && rxb == 0) { xSemaphoreGive(s_lock); return ESP_ERR_TIMEOUT; }
    if (rxb == 0) { xSemaphoreGive(s_lock); return ESP_ERR_TIMEOUT; }
    uint8_t lenb = 0;
    fifo_read(s_spi, &lenb, 1);
    size_t plen = lenb;
    if (plen > cap) plen = cap;
    uint8_t tmp[64];
    int want = (int)(lenb < sizeof(tmp) ? lenb : sizeof(tmp));
    if (want > 0) fifo_read(s_spi, tmp, want);
    uint8_t st[2] = { 0, 0 };
    uint8_t avail = reg_read(s_spi, REG_RXBYTES) & 0x7F;
    if (avail >= 2) fifo_read(s_spi, st, 2);
    size_t cpy = plen < (size_t)want ? plen : (size_t)want;
    memcpy(buf, tmp, cpy);
    if (out_len) *out_len = lenb;
    if (rssi_dbx2) {
        int raw = st[0];
        *rssi_dbx2 = (raw >= 128 ? raw - 256 : raw) - 148;
    }
    if (lqi) *lqi = st[1] & 0x7F;
    if (crc_ok) *crc_ok = (st[1] & 0x80) != 0;
    // restart RX for the next packet (flush + SRX, band reasserted)
    idle();
    strobe(s_spi, ST_SFRX);
    set_band_switches();
    strobe(s_spi, ST_SRX);
    xSemaphoreGive(s_lock);
    s_rx_count++;
    return ESP_OK;
}
