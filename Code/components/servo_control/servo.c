#include "servo.h"
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "position.h"
#include "servo_calibration.h"

#define SERVO_PWM_HZ 50U
#define SERVO_FRAME_US (1000000U / SERVO_PWM_HZ)
#define SERVO_PWM_BITS LEDC_TIMER_16_BIT
#define SERVO_SPEED_MODE LEDC_LOW_SPEED_MODE
#define SERVO_TIMER LEDC_TIMER_0

// The first configured output uses GPIO5, including single-output builds.
static const gpio_num_t servo_pins[] = {GPIO_NUM_5, GPIO_NUM_19};
static int pwm_outputs[] = {-1, -1};
#define SERVO_CHANNELS (sizeof(servo_pins) / sizeof(servo_pins[0]))

_Static_assert(SERVO_MAX_US < SERVO_FRAME_US, "Servo pulse must fit in a PWM frame");
_Static_assert(sizeof(pwm_outputs) / sizeof(pwm_outputs[0]) == SERVO_CHANNELS,
               "Each servo pin needs an output slot");

static uint32_t pulse_duty(unsigned pulse_us)
{
    return (pulse_us * (1U << SERVO_PWM_BITS) + SERVO_FRAME_US / 2) / SERVO_FRAME_US;
}

void servo_init(unsigned outputs)
{
    const ledc_timer_config_t timer = {
        .speed_mode = SERVO_SPEED_MODE,
        .duty_resolution = SERVO_PWM_BITS,
        .timer_num = SERVO_TIMER,
        .freq_hz = SERVO_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    unsigned channel = 0;
    for (unsigned output = 0; output < 16; ++output) {
        if (!(outputs & (1U << output))) continue;
        ESP_ERROR_CHECK(channel < SERVO_CHANNELS ? ESP_OK : ESP_ERR_NOT_SUPPORTED);
        const ledc_channel_config_t config = {
            .gpio_num = servo_pins[channel],
            .speed_mode = SERVO_SPEED_MODE,
            .channel = channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = SERVO_TIMER,
            .duty = pulse_duty((unsigned)servo_pulse_us(0)),
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&config));
        pwm_outputs[channel++] = output;
        ESP_LOGI("servo", "Output %u: direct PWM on GPIO%d at %u Hz",
                 output, config.gpio_num, SERVO_PWM_HZ);
    }
}

esp_err_t servo_set_position(unsigned output, int detents)
{
    if (output >= 16 || detents < 0 || detents > ENCODER_DETENTS_PER_REV) {
        return ESP_ERR_INVALID_ARG;
    }
    for (unsigned channel = 0; channel < SERVO_CHANNELS; ++channel) {
        if (pwm_outputs[channel] == (int)output) {
            esp_err_t err = ledc_set_duty(SERVO_SPEED_MODE, channel,
                                         pulse_duty((unsigned)servo_pulse_us(detents)));
            if (err != ESP_OK) return err;
            return ledc_update_duty(SERVO_SPEED_MODE, channel);
        }
    }
    return ESP_ERR_INVALID_ARG;
}

int servo_pulse_us(int detents)
{
    return SERVO_MIN_US +
           detents * (SERVO_MAX_US - SERVO_MIN_US) / ENCODER_DETENTS_PER_REV;
}

int servo_angle(int detents)
{
    if (SERVO_MEASURED_TRAVEL_DEG == 0) return -1;
    return (detents * SERVO_MEASURED_TRAVEL_DEG + ENCODER_DETENTS_PER_REV / 2) /
           ENCODER_DETENTS_PER_REV;
}
