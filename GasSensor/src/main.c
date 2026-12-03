#include "detector_link.h"
#include "gas_alarm.h"
#include <inttypes.h>
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_now_stop.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "network_peers.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "stop_button.h"

#define MQ2_POWER GPIO_NUM_16
#define MQ5_POWER GPIO_NUM_17
#define MQ2_ADC ADC_CHANNEL_6 // GPIO34 on ADC1, which remains available with Wi-Fi.
#define MQ5_ADC ADC_CHANNEL_7 // GPIO35 on ADC1.
#define ALARM_LED GPIO_NUM_2
#define ALARM_BUZZER GPIO_NUM_4
#define SAMPLE_MS 50
#define SAMPLES_PER_AVERAGE 20

// ESP-IDF renamed the highest attenuation setting and later removed the alias.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 3)
#define MQ_ADC_ATTENUATION ADC_ATTEN_DB_12
#else
#define MQ_ADC_ATTENUATION ADC_ATTEN_DB_11
#endif

static const char *TAG = "gas_detector";
static nvs_handle_t memory;
static gas_latch_t saved_latch;
static adc_oneshot_unit_handle_t adc;

typedef struct {
    uint32_t last_read;
    int mq2_sum;
    int mq5_sum;
    unsigned count;
} sample_window_t;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static esp_err_t load_state(uint32_t *session)
{
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) return err;
    err = nvs_open("gas_alarm", NVS_READWRITE, &memory);
    if (err != ESP_OK) return err;

    uint8_t stored = GAS_LATCH_NONE;
    err = nvs_get_u8(memory, "latch", &stored);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) return err;
    if (stored > GAS_LATCH_REAL) return ESP_ERR_INVALID_STATE;
    saved_latch = (gas_latch_t)stored;

    uint32_t last_session = 0;
    err = nvs_get_u32(memory, "session", &last_session);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) return err;
    uint32_t next = last_session + 1;
    if (!next) next = 1;
    err = nvs_set_u32(memory, "session", next);
    if (err == ESP_OK) err = nvs_commit(memory);
    if (err == ESP_OK) *session = next;
    return err;
}

static void save_latch(gas_alarm_t *alarm)
{
    if (alarm->fault || alarm->latch == saved_latch) return;

    esp_err_t err = nvs_set_u8(memory, "latch", (uint8_t)alarm->latch);
    if (err == ESP_OK) err = nvs_commit(memory);
    if (err == ESP_OK) {
        saved_latch = alarm->latch;
    } else {
        ESP_LOGE(TAG, "Could not persist alarm latch: %s", esp_err_to_name(err));
        alarm->fault = true;
    }
}

static esp_err_t init_adc(void)
{
    const adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    esp_err_t err = adc_oneshot_new_unit(&unit, &adc);
    if (err != ESP_OK) return err;

    const adc_oneshot_chan_cfg_t channel = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = MQ_ADC_ATTENUATION,
    };
    err = adc_oneshot_config_channel(adc, MQ2_ADC, &channel);
    if (err != ESP_OK) return err;
    return adc_oneshot_config_channel(adc, MQ5_ADC, &channel);
}

static void sample_sensors(gas_alarm_t *alarm, sample_window_t *window, uint32_t now)
{
    if (alarm->fault || !gas_alarm_can_sample(alarm, now) ||
        now - window->last_read < SAMPLE_MS) {
        return;
    }

    int mq2;
    int mq5;
    if (adc_oneshot_read(adc, MQ2_ADC, &mq2) != ESP_OK ||
        adc_oneshot_read(adc, MQ5_ADC, &mq5) != ESP_OK) {
        ESP_LOGE(TAG, "MQ sensor ADC read failed");
        alarm->fault = true;
        return;
    }

    window->last_read = now;
    window->mq2_sum += mq2;
    window->mq5_sum += mq5;
    if (++window->count == SAMPLES_PER_AVERAGE) {
        mq2 = window->mq2_sum / SAMPLES_PER_AVERAGE;
        mq5 = window->mq5_sum / SAMPLES_PER_AVERAGE;
        gas_alarm_sample(alarm, now, mq2, mq5);
        ESP_LOGI(TAG, "MQ-2=%d MQ-5=%d", mq2, mq5);
        *window = (sample_window_t){.last_read = now};
    }
}

static void update_snapshot(detector_link_t *link, gas_alarm_t *alarm)
{
    save_latch(alarm);
    stop_phase_t phase = gas_alarm_phase(alarm);
    if (detector_link_update(link, phase, alarm->event)) {
        ESP_LOGI(TAG, "State=%d event=%" PRIu32, phase, alarm->event);
    }
}

static void receive_from_servo(detector_link_t *link, gas_alarm_t *alarm, uint32_t now)
{
    stop_message_t incoming;
    if (esp_now_stop_receive(&incoming) && detector_link_receive(link, incoming)) {
        gas_alarm_press(alarm, false, now);
        update_snapshot(link, alarm);
    }
}

static void update_alert(stop_phase_t phase, uint32_t now)
{
    bool blink = (now / 250) % 2 == 0;
    bool audible = phase == STOP_TEST || phase == STOP_GAS || phase == STOP_FAULT;
    gpio_set_level(ALARM_LED, phase == STOP_WARMING ? blink : phase != STOP_READY);
    gpio_set_level(ALARM_BUZZER, audible && blink);
}

void app_main(void)
{
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << MQ2_POWER) | (1ULL << MQ5_POWER) |
                        (1ULL << ALARM_LED) | (1ULL << ALARM_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));
    gpio_set_level(ALARM_LED, 0);
    gpio_set_level(ALARM_BUZZER, 0);
    gpio_set_level(MQ2_POWER, 1);
    gpio_set_level(MQ5_POWER, 1);
    uint32_t powered_at = now_ms();
    ESP_LOGI(TAG, "Both heaters on, warming up for %d seconds", GAS_WARMUP_MS / 1000);
    stop_button_init();

    detector_link_t link = {0};
    esp_err_t memory_err = load_state(&link.snapshot.session);
    esp_err_t adc_err = init_adc();
    gas_alarm_t alarm;
    gas_alarm_init(&alarm, powered_at, saved_latch);
    alarm.fault = memory_err != ESP_OK || adc_err != ESP_OK;
    if (alarm.fault) {
        ESP_LOGE(TAG, "Detector initialization failed: NVS=%s ADC=%s",
                 esp_err_to_name(memory_err), esp_err_to_name(adc_err));
    }

    const uint8_t peer[6] = SERVO_MAC;
    esp_err_t radio_err = esp_now_stop_init(peer);
    if (radio_err != ESP_OK) ESP_LOGE(TAG, "ESP-NOW: %s", esp_err_to_name(radio_err));

    sample_window_t window = {0};
    const TickType_t period = (10 * configTICK_RATE_HZ + 999) / 1000;
    for (;;) {
        uint32_t now = now_ms();
        sample_sensors(&alarm, &window, now);
        if (stop_button_pressed_event()) gas_alarm_press(&alarm, true, now);
        update_snapshot(&link, &alarm);
        receive_from_servo(&link, &alarm, now);
        stop_message_t outgoing;
        if (radio_err == ESP_OK && detector_link_next(&link, now, &outgoing)) {
            esp_now_stop_send(outgoing);
        }
        update_alert(link.snapshot.phase, now);
        vTaskDelay(period);
    }
}
