#include <stdint.h>
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Unloaded servo / disconnected test rig only.
#define SERVO_GPIO             GPIO_NUM_18
#define ENCODER_A_GPIO         GPIO_NUM_32
#define ENCODER_B_GPIO         GPIO_NUM_33

#define ENCODER_DETENTS_PER_REV 20
#define EDGES_PER_DETENT       4
#define ENCODER_DIRECTION      1   // Change to -1 to reverse direction.
#define MAX_POSITION_DEG       360

#define PWM_FREQ_HZ            50
#define PWM_BITS               16
#define SERVO_MIN_US           1000
#define SERVO_MAX_US           2000
#define STARTUP_SETTLE_MS      750

static portMUX_TYPE encoder_lock = portMUX_INITIALIZER_UNLOCKED;
static int position_detents = 0;
static int edge_accumulator = 0;
static uint8_t previous_state;

// Index: previous AB state in bits 3:2, current AB state in bits 1:0.
static const int8_t quadrature_table[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

static uint8_t encoder_state(void)
{
    return (uint8_t)((gpio_get_level(ENCODER_A_GPIO) << 1) |
                     gpio_get_level(ENCODER_B_GPIO));
}

static void encoder_isr(void *arg)
{
    (void)arg;
    portENTER_CRITICAL_ISR(&encoder_lock);
    uint8_t state = encoder_state();
    uint8_t old = previous_state;
    previous_state = state;

    // Both inputs changing at once is not a valid quadrature transition.
    if ((old ^ state) == 3) {
        edge_accumulator = 0;
    } else {
        edge_accumulator += ENCODER_DIRECTION *
                            quadrature_table[(old << 2) | state];

        if (edge_accumulator >= EDGES_PER_DETENT) {
            if (position_detents < ENCODER_DETENTS_PER_REV) {
                position_detents++;
            }
            edge_accumulator = 0;
        } else if (edge_accumulator <= -EDGES_PER_DETENT) {
            if (position_detents > 0) {
                position_detents--;
            }
            edge_accumulator = 0;
        }
    }
    portEXIT_CRITICAL_ISR(&encoder_lock);
}

static void encoder_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << ENCODER_A_GPIO) |
                        (1ULL << ENCODER_B_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_A_GPIO, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_B_GPIO, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_set_intr_type(ENCODER_A_GPIO, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_set_intr_type(ENCODER_B_GPIO, GPIO_INTR_ANYEDGE));
    previous_state = encoder_state();
    ESP_ERROR_CHECK(gpio_intr_enable(ENCODER_A_GPIO));
    ESP_ERROR_CHECK(gpio_intr_enable(ENCODER_B_GPIO));
}

static int encoder_get_position(void)
{
    portENTER_CRITICAL(&encoder_lock);
    int position = position_detents;
    portEXIT_CRITICAL(&encoder_lock);
    return position;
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

static void servo_write_us(int pulse_us)
{
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * PWM_FREQ_HZ *
                               (1UL << PWM_BITS)) / 1000000UL);
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

static int position_to_pulse(int detents)
{
    return SERVO_MIN_US +
           detents * (SERVO_MAX_US - SERVO_MIN_US) / ENCODER_DETENTS_PER_REV;
}

void app_main(void)
{
    servo_init();

    // Command the calibrated minimum on boot. This is not verified homing.
    servo_write_us(SERVO_MIN_US);
    printf("Startup: commanding minimum servo position (%d us)\n", SERVO_MIN_US);
    vTaskDelay(pdMS_TO_TICKS(STARTUP_SETTLE_MS));

    encoder_init();
    int last_position = 0;
    printf("Encoder ready: 0 degrees requested, range 0-%d degrees\n",
           MAX_POSITION_DEG);

    while (1) {
        int position = encoder_get_position();

        if (position != last_position) {
            int pulse = position_to_pulse(position);
            servo_write_us(pulse);
            printf("Requested: %d deg | Detents: %d/%d | PWM: %d us\n",
                   position * MAX_POSITION_DEG / ENCODER_DETENTS_PER_REV,
                   position, ENCODER_DETENTS_PER_REV, pulse);
            last_position = position;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
