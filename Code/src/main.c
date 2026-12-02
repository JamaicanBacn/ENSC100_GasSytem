#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Standalone bench test. Do not connect to a live appliance.
#define SERVO_GPIO       18
#define POT_CHANNEL      ADC_CHANNEL_6  // ADC1, GPIO34 on ESP32
#define PWM_FREQ_HZ      50
#define PWM_BITS         16
#define SERVO_MIN_US     1000
#define SERVO_MAX_US     2000
// Adjust these using the observed raw readings at the pot endpoints.
#define POT_MIN_RAW      0
#define POT_MAX_RAW      4095
#define SAMPLE_COUNT     16
#define DEAD_BAND_US     3

static adc_oneshot_unit_handle_t adc;

static void pot_init(void)
{
    adc_oneshot_unit_init_cfg_t unit = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &adc));

    adc_oneshot_chan_cfg_t channel = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, POT_CHANNEL, &channel));
}

static int read_pot(void)
{
    int sum = 0;
    for (int i = 0; i < SAMPLE_COUNT; i++) {
        int raw;
        ESP_ERROR_CHECK(adc_oneshot_read(adc, POT_CHANNEL, &raw));
        sum += raw;
    }
    return sum / SAMPLE_COUNT;
}

static void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_16_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

static int pot_to_pulse(int raw)
{
    if (raw < POT_MIN_RAW) raw = POT_MIN_RAW;
    if (raw > POT_MAX_RAW) raw = POT_MAX_RAW;

    return SERVO_MIN_US +
        (raw - POT_MIN_RAW) * (SERVO_MAX_US - SERVO_MIN_US) /
        (POT_MAX_RAW - POT_MIN_RAW);
}

static void servo_write_us(int pulse_us)
{
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * PWM_FREQ_HZ *
                               (1UL << PWM_BITS)) / 1000000UL);
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

void app_main(void)
{
    pot_init();
    servo_init();

    int last_pulse = -100;
    unsigned count = 0;

    while (1) {
        int raw = read_pot();
        int pulse = pot_to_pulse(raw);

        // Reject tiny ADC fluctuations but always allow exact endpoints.
        if (abs(pulse - last_pulse) >= DEAD_BAND_US ||
            ((pulse == SERVO_MIN_US || pulse == SERVO_MAX_US) &&
             pulse != last_pulse)) {
            servo_write_us(pulse);
            last_pulse = pulse;
        }

        if (count++ % 25 == 0) {
            printf("ADC: %d | Requested: %d us | PWM: %d us\n",
                   raw, pulse, last_pulse);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
