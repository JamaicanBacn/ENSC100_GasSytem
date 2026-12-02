#include "controller.h"
#include "display.h"
#include "encoder.h"
#include "esp_log.h"
#include "esp_now_stop.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "position.h"
#include "position_memory.h"
#include "servo.h"
#include "stop_button.h"

#define LOOP_MS 10
#define LOG_INTERVAL_MS 1000
#define ENCODER_TRAVEL_DEG 360
// Keep automatic motion to a saved position disabled on startup.
#define BENCH_RESTORE_ON_BOOT 0

static const char *TAG = "controller";

static void log_status(encoder_sample_t encoder, int position, bool stopped)
{
    ESP_LOGI(TAG, "CLK=%d DT=%d SW=%d edges=%lu dial=%d deg servo_est=%d deg PWM=%d us stop=%s",
             encoder.a, encoder.b, stop_button_level(), (unsigned long)encoder.edges,
             position * ENCODER_TRAVEL_DEG / ENCODER_DETENTS_PER_REV,
             servo_angle(position), servo_pulse_us(position), stopped ? "ON" : "OFF");
}

void controller_run(void)
{
    // Keep the servo at its minimum while the inputs and stored state initialize.
    servo_init();
    bool held_at_boot = stop_button_init();
    encoder_init();

    int saved_position;
    bool saved_stop;
    bool have_saved_command;
    esp_err_t memory_err = position_memory_init(&saved_position, &saved_stop,
                                                &have_saved_command);
    if (memory_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS load failed: %s", esp_err_to_name(memory_err));
    }

    esp_err_t radio_err = esp_now_stop_init();
    if (radio_err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW initialization failed: %s", esp_err_to_name(radio_err));
    }

    bool stopped = held_at_boot || saved_stop || memory_err != ESP_OK || radio_err != ESP_OK;
    int position = !stopped && BENCH_RESTORE_ON_BOOT ? saved_position : 0;
    int remembered = !stopped && have_saved_command && !BENCH_RESTORE_ON_BOOT
                     ? saved_position : -1;

    encoder_set_state(stopped, position);
    servo_set_position(position);
    display_start(position, stopped, remembered);

    bool save_pending = stopped && !saved_stop && !position_memory_save(0, true);
    TickType_t last_log = xTaskGetTickCount();
    const TickType_t period = (LOOP_MS * configTICK_RATE_HZ + 999) / 1000;
    vTaskPrioritySet(NULL, 2);
    ESP_LOGI(TAG, "Control loop ready: detents=%d stop=%d", position, stopped);

    for (;;) {
        bool pressed = stop_button_pressed_event();
        esp_now_stop_state_t remote = esp_now_stop_poll();

        // Remote assertions win over a simultaneous local press. Release
        // only permits the operator to clear the latched stop locally.
        bool next_stop = stopped;
        if (remote.active || remote.asserted) {
            next_stop = true;
        } else if (pressed && radio_err == ESP_OK) {
            next_stop = !stopped;
        }

        bool stop_changed = next_stop != stopped;
        if (stop_changed) {
            stopped = next_stop;
            encoder_set_state(stopped, 0);
        }

        encoder_sample_t encoder = encoder_sample();
        // Apply zero on the clear iteration even if an encoder edge arrives
        // between the reset and the sample.
        int next_position = stopped || stop_changed ? 0 : encoder.position;
        if (stop_changed || next_position != position) {
            position = next_position;
            servo_set_position(position);
            if (stop_changed) {
                ESP_LOGI(TAG, "Stop %s; command reset to zero", stopped ? "ACTIVE" : "CLEARED");
            }
            display_update(position, stopped, -1);
            save_pending = !position_memory_save(position, stopped);
        }

        TickType_t now = xTaskGetTickCount();
        if (now - last_log >= pdMS_TO_TICKS(LOG_INTERVAL_MS)) {
            if (save_pending) {
                save_pending = !position_memory_save(position, stopped);
            }
            log_status(encoder, position, stopped);
            last_log = now;
        }

        vTaskDelay(period);
    }
}
