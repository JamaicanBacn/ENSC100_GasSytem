#include <stdint.h>
#include <stdbool.h>
#include "lcd.h"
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
#define ENCODER_SW_GPIO        GPIO_NUM_27
#define SWITCH_DEBOUNCE_MS     30
#define LOOP_MS                10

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
static bool emergency_active = false;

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

    // Track input state, but discard all movement during a stop.
    if (emergency_active || (old ^ state) == 3) {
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

static void encoder_set_emergency(bool active)
{
    portENTER_CRITICAL(&encoder_lock);
    emergency_active = active;
    position_detents = 0;
    edge_accumulator = 0;
    previous_state = encoder_state();
    portEXIT_CRITICAL(&encoder_lock);
}

static void switch_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = 1ULL << ENCODER_SW_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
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

static void display_state(int position, bool stopped)
{
    char line[32];
    unsigned angle = (unsigned)(position * MAX_POSITION_DEG /
                                ENCODER_DETENTS_PER_REV);
    snprintf(line, sizeof(line), "Heat: %3u deg", angle);
    lcd_write_line(0, line);
    lcd_write_line(1, stopped ? "EMERGENCY STOP" :
                              (position == 0 ? "OFF - COMMAND" : "NORMAL - SET"));
}

void app_main(void)
{
    servo_init();
    servo_write_us(SERVO_MIN_US);
    switch_init();
    vTaskDelay(pdMS_TO_TICKS(STARTUP_SETTLE_MS));
    encoder_init();

    // A button held at startup enters the stopped state.
    bool raw_pressed = gpio_get_level(ENCODER_SW_GPIO) == 0;
    bool stable_pressed = raw_pressed;
    bool stopped = raw_pressed;
    TickType_t raw_changed = xTaskGetTickCount();
    encoder_set_emergency(stopped);

    lcd_init();
    display_state(0, stopped);
    int last_position = 0;

    while (1) {
        bool sample = gpio_get_level(ENCODER_SW_GPIO) == 0;
        TickType_t now = xTaskGetTickCount();
        bool state_changed = false;

        if (sample != raw_pressed) {
            raw_pressed = sample;
            raw_changed = now;
        }

        if (raw_pressed != stable_pressed &&
            (now - raw_changed) >= pdMS_TO_TICKS(SWITCH_DEBOUNCE_MS)) {
            stable_pressed = raw_pressed;
            if (stable_pressed) {
                // First press latches stop. A separate press clears it at zero.
                stopped = !stopped;
                encoder_set_emergency(stopped);
                servo_write_us(SERVO_MIN_US);
                state_changed = true;
                printf("Emergency stop: %s\n", stopped ? "ACTIVE" : "CLEARED");
            }
        }

        int position = stopped ? 0 : encoder_get_position();
        if (state_changed || position != last_position) {
            servo_write_us(position_to_pulse(position));
            display_state(position, stopped);
            printf("Command: %d deg | Stop: %s\n",
                   position * MAX_POSITION_DEG / ENCODER_DETENTS_PER_REV,
                   stopped ? "ACTIVE" : "CLEAR");
            last_position = position;
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_MS) > 0 ? pdMS_TO_TICKS(LOOP_MS) : 1);
    }
}
