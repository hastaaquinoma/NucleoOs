// nucleo_led — WS2812 on GPIO21 via RMT copy encoder. See nucleo_led.h.
#include "nucleo_led.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define LED_GPIO        21
#define LED_RES_HZ      10000000   // 100 ns tick
// WS2812 symbols (10 MHz ticks): bit 0 = 0.4 us high + 0.9 us low,
// bit 1 = 0.8 us high + 0.5 us low; latch/reset = 50 us low.
#define SYM_BIT0_HI     4
#define SYM_BIT0_LO     9
#define SYM_BIT1_HI     8
#define SYM_BIT1_LO     5
#define SYM_RESET_TICKS 500

static const char *TAG = "led";
static rmt_channel_handle_t s_chan;
static rmt_encoder_handle_t s_enc;
static SemaphoreHandle_t s_lock;

static void sym_bit(rmt_symbol_word_t *s, int bit)
{
    s->level0 = 1;
    s->duration0 = bit ? SYM_BIT1_HI : SYM_BIT0_HI;
    s->level1 = 0;
    s->duration1 = bit ? SYM_BIT1_LO : SYM_BIT0_LO;
}

esp_err_t nucleo_led_init(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (s_chan) return ESP_OK;
    if (!s_lock) return ESP_ERR_NO_MEM;

    rmt_tx_channel_config_t txcfg = {
        .gpio_num = LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = LED_RES_HZ,
        .mem_block_symbols = 64,          // 24 bits x 1 symbol + reset fits
        .trans_queue_depth = 2,
    };
    esp_err_t err = rmt_new_tx_channel(&txcfg, &s_chan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "rmt channel on GPIO%d failed: %s", LED_GPIO, esp_err_to_name(err));
        s_chan = NULL;
        return err;
    }
    rmt_copy_encoder_config_t copy_cfg = {};
    err = rmt_new_copy_encoder(&copy_cfg, &s_enc);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "rmt encoder failed: %s", esp_err_to_name(err));
        rmt_del_channel(s_chan); s_chan = NULL; s_enc = NULL;
        return err;
    }
    err = rmt_enable(s_chan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "rmt enable failed: %s", esp_err_to_name(err));
        rmt_del_encoder(s_enc); rmt_del_channel(s_chan);
        s_chan = NULL; s_enc = NULL;
        return err;
    }
    ESP_LOGI(TAG, "WS2812 ready on GPIO%d (RMT @10 MHz)", LED_GPIO);
    return ESP_OK;
}

bool nucleo_led_present(void) { return s_chan != NULL; }

static void send_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_chan || !s_enc) return;
    // WS2812 wire order is GRB, MSB first.
    const uint8_t grb[3] = { g, r, b };
    rmt_symbol_word_t syms[25];
    int n = 0;
    for (int i = 0; i < 3; i++)
        for (int bit = 7; bit >= 0; bit--)
            sym_bit(&syms[n++], (grb[i] >> bit) & 1);
    syms[n].level0 = 0; syms[n].duration0 = SYM_RESET_TICKS;
    syms[n].level1 = 0; syms[n].duration1 = 1;
    n++;

    rmt_transmit_config_t tcfg = { .loop_count = 0 };
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (rmt_transmit(s_chan, s_enc, syms, (size_t)n * sizeof(syms[0]), &tcfg) == ESP_OK)
        rmt_tx_wait_all_done(s_chan, 100);
    xSemaphoreGive(s_lock);
}

void nucleo_led_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (nucleo_led_init() != ESP_OK) return;
    send_rgb(r, g, b);
}

void nucleo_led_off(void)
{
    if (!s_chan) return;                    // never lit: don't spin up the channel for nothing
    send_rgb(0, 0, 0);
}
