#include "servo.h"
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "position.h"

#define SERVO_GPIO GPIO_NUM_18
#define PWM_FREQ_HZ 50
#define PWM_RESOLUTION LEDC_TIMER_16_BIT
#define SERVO_MIN_US 544
#define SERVO_MAX_US 2400
#define SERVO_TRAVEL_DEG 180

static uint32_t pulse_to_duty(int pulse_us)
{
    return (uint32_t)((uint64_t)pulse_us * PWM_FREQ_HZ *
                      (1UL << PWM_RESOLUTION) / 1000000UL);
}

void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RESOLUTION,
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
        .duty = pulse_to_duty(SERVO_MIN_US),
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

void servo_set_position(int detents)
{
    uint32_t duty = pulse_to_duty(servo_pulse_us(detents));
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

int servo_pulse_us(int detents)
{
    return SERVO_MIN_US +
           detents * (SERVO_MAX_US - SERVO_MIN_US) / ENCODER_DETENTS_PER_REV;
}

// This is the nominal command angle. The bench rig has no shaft feedback.
int servo_angle(int detents)
{
    return (detents * SERVO_TRAVEL_DEG + ENCODER_DETENTS_PER_REV / 2) /
           ENCODER_DETENTS_PER_REV;
}
