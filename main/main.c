#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_err.h"

#define LDR_PIN             GPIO_NUM_4       /* ADC1_CH3 на ESP32-S3 */
#define LED_PIN             GPIO_NUM_13
#define LDR_ATTEN           ADC_ATTEN_DB_12  /* діапазон ~0–3.1 В */
#define ADC_FULL_SCALE_MV   3100             /* лише якщо калібрування недоступне */
#define ADC_RAW_MAX         4095

#define SAMPLE_PERIOD_MS    50
#define SMA_WINDOW          16               /* 16 × 50 мс = 0.8 с */
#define DARK_ON_MV          1000             /* SMA нижче — темно, LED вмикається */
#define LIGHT_OFF_MV        1400             /* SMA вище — світло, LED вимикається */
#define LOG_EVERY_SAMPLES   10               /* періодичний лог раз на 0.5 с */

_Static_assert(DARK_ON_MV < LIGHT_OFF_MV, "нижній поріг має бути меншим за верхній");
_Static_assert(SAMPLE_PERIOD_MS >= 10, "при CONFIG_FREERTOS_HZ=100 менше 10 мс = 0 тіків");

static const char *TAG = "ldr";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;
static adc_channel_t             s_chan;

/* ---------- SMA: кільцевий буфер + накопичена сума, O(1) на вибірку ---------- */
typedef struct {
    int      buf[SMA_WINDOW];
    int32_t  sum;
    uint16_t idx;
} sma_t;

static void sma_init(sma_t *s, int value)
{
    for (int i = 0; i < SMA_WINDOW; i++) {
        s->buf[i] = value;      /* заповнюємо першим значенням, щоб не стартувати з нуля */
    }
    s->sum = (int32_t)value * SMA_WINDOW;
    s->idx = 0;
}

static int sma_update(sma_t *s, int value)
{
    s->sum += value - s->buf[s->idx];   /* додали нове, відняли найстаріше */
    s->buf[s->idx] = value;
    s->idx = (s->idx + 1) % SMA_WINDOW;
    return (int)(s->sum / SMA_WINDOW);
}

/* ---------- Гістерезис: між порогами стан не змінюється ---------- */
static bool led_decide(bool led_on, int mv)
{
    if (!led_on && mv < DARK_ON_MV) {
        return true;
    }
    if (led_on && mv > LIGHT_OFF_MV) {
        return false;
    }
    return led_on;
}

/* ---------- ADC1 oneshot ---------- */
static void ldr_adc_init(void)
{
    adc_unit_t unit;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(LDR_PIN, &unit, &s_chan));
    ESP_ERROR_CHECK(unit == ADC_UNIT_1 ? ESP_OK : ESP_ERR_INVALID_ARG);  /* ADC2 конфліктує з Wi-Fi */

    adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&ucfg, &s_adc));

    adc_oneshot_chan_cfg_t ccfg = { .atten = LDR_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_chan, &ccfg));

    adc_cali_curve_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1, .chan = s_chan, .atten = LDR_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal, &s_cali) != ESP_OK) {
        ESP_LOGW(TAG, "калібрування ADC недоступне - значення грубі");
        s_cali = NULL;
    }
}

static int ldr_read_mv(void)
{
    int raw, mv;
    if (adc_oneshot_read(s_adc, s_chan, &raw) != ESP_OK) {
        return -1;
    }
    if (s_cali && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) {
        return mv;
    }
    return raw * ADC_FULL_SCALE_MV / ADC_RAW_MAX;
}

/* ---------- Задача ---------- */
static void ldr_task(void *arg)
{
    sma_t sma;
    int first = ldr_read_mv();
    sma_init(&sma, first < 0 ? 0 : first);

    bool led_on = led_decide(false, first);
    gpio_set_level(LED_PIN, led_on);

    uint32_t n = 0;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));   /* рівний період без дрейфу */

        int mv = ldr_read_mv();
        if (mv < 0) {
            continue;
        }
        int avg = sma_update(&sma, mv);

        bool next = led_decide(led_on, avg);
        if (next != led_on) {
            led_on = next;
            gpio_set_level(LED_PIN, led_on);
            ESP_LOGI(TAG, "%s: SMA %d мВ -> LED %s",
                     led_on ? "темно" : "світло", avg, led_on ? "ON" : "OFF");
        }
        if (++n % LOG_EVERY_SAMPLES == 0) {
            ESP_LOGI(TAG, "сире %4d мВ, SMA %4d мВ, LED %s", mv, avg, led_on ? "ON" : "OFF");
        }
    }
}

void app_main(void)
{
    gpio_config_t led = {
        .pin_bit_mask = 1ULL << LED_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led));
    gpio_set_level(LED_PIN, 0);

    ldr_adc_init();
    ESP_LOGI(TAG, "LDR на GPIO%d (ADC1 ch%d), LED на GPIO%d, пороги %d/%d мВ",
             LDR_PIN, s_chan, LED_PIN, DARK_ON_MV, LIGHT_OFF_MV);

    xTaskCreate(ldr_task, "ldr_task", 4096, NULL, 5, NULL);
}