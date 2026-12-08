#include "stop_button.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BUTTON_GPIO GPIO_NUM_27
#define DEBOUNCE_MS 30

static bool raw_pressed;
static bool stable_pressed;
static TickType_t raw_changed;

int stop_button_level(void)
{
    return gpio_get_level(BUTTON_GPIO);
}

bool stop_button_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
    raw_pressed = stable_pressed = stop_button_level() == 0;
    raw_changed = xTaskGetTickCount();
    return stable_pressed;
}

bool stop_button_pressed_event(void)
{
    TickType_t now = xTaskGetTickCount();
    bool sample = stop_button_level() == 0;
    if (sample != raw_pressed) {
        raw_pressed = sample;
        raw_changed = now;
    }

    // Round up to preserve debounce time at lower scheduler tick rates.
    TickType_t debounce_ticks = (DEBOUNCE_MS * configTICK_RATE_HZ + 999) / 1000;
    if (raw_pressed == stable_pressed || now - raw_changed < debounce_ticks) {
        return false;
    }

    stable_pressed = raw_pressed;
    return stable_pressed;
}
