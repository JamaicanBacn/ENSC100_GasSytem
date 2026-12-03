#include "controller.h"
#include <stdio.h>
#include "display.h"
#include "encoder.h"
#include "esp_log.h"
#include "esp_now_stop.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "network_peers.h"
#include "position.h"
#include "position_memory.h"
#include "remote_stop.h"
#include "servo.h"
#include "stop_button.h"

#define LOOP_MS 10
#define LOG_INTERVAL_MS 1000
#define STARTUP_ZERO_HOLD_MS 1000
#define ENCODER_TRAVEL_DEG 360

static const char *TAG = "controller";

static void command_servo(int position, bool remote_stop)
{
    esp_err_t err = servo_set_position(position);
    if (err != ESP_OK) {
        // Require a local clear after reboot if the PWM command could not be applied.
        position_memory_save(0, true, remote_stop);
        ESP_ERROR_CHECK(err);
    }
}

static void log_status(encoder_sample_t encoder, int position, bool stopped,
                       const char *status_label)
{
    char estimate[24] = "uncalibrated";
    int angle = servo_angle(position);
    if (angle >= 0) snprintf(estimate, sizeof(estimate), "%d deg", angle);

    ESP_LOGI(TAG, "CLK=%d DT=%d SW=%d edges=%lu dial=%d deg servo_est=%s PWM=%d us stop=%s",
             encoder.a, encoder.b, stop_button_level(), (unsigned long)encoder.edges,
             position * ENCODER_TRAVEL_DEG / ENCODER_DETENTS_PER_REV,
             estimate, servo_pulse_us(position), stopped ? status_label : "OFF");
}

static const char *display_status_label(const remote_stop_t *remote, uint64_t now,
                                        bool local_stop, bool returning_to_zero)
{
    if (local_stop && !remote->latched) return "EMERGENCY STOP";
    if (returning_to_zero && !remote->latched) return "RETURNING TO 0";
    if (!remote_stop_live(remote, now)) {
        return remote->latched ? "STOP - NO LINK" : "MANUAL - NO LINK";
    }

    switch (remote->snapshot.phase) {
    case STOP_WARMING: return remote->latched ? "STOP - WARMUP" : "MANUAL - WARMUP";
    case STOP_TEST: return "TEST STOP";
    case STOP_GAS: return "GAS - PRESS ACK";
    case STOP_ACKNOWLEDGED: return "GAS ACK - WAIT";
    case STOP_RESET_READY: return "GAS RESET READY";
    case STOP_FAULT: return "GAS SENSOR FAULT";
    case STOP_READY: return NULL;
    }

    return "GAS LINK FAULT";
}

void controller_run(void)
{
    servo_init();
    bool held_at_boot = stop_button_init();
    encoder_init();

    position_record_t saved;
    esp_err_t memory_err = position_memory_init(&saved);
    if (memory_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS load failed: %s", esp_err_to_name(memory_err));
    }
    bool local_stop = held_at_boot || saved.local_stop || memory_err != ESP_OK;
    remote_stop_t remote = {.latched = saved.remote_stop};
    bool save_pending = local_stop && !saved.local_stop &&
                        !position_memory_save(0, true, remote.latched);
    // Reissue zero with the PCA9685 awake and give the shaft time to return.
    command_servo(0, remote.latched);
    const uint64_t zero_started = (uint64_t)(esp_timer_get_time() / 1000);
    bool stopped = true;
    encoder_set_state(true, 0);

    const uint8_t peer[6] = DETECTOR_MAC;
    esp_err_t radio_err = esp_now_stop_init(peer);
    if (radio_err != ESP_OK) ESP_LOGE(TAG, "ESP-NOW: %s", esp_err_to_name(radio_err));

    int position = 0;
    int remembered = !local_stop && !remote.latched && saved.has_record ? saved.position : -1;
    const char *status_label = display_status_label(&remote, zero_started, local_stop, true);
    display_start(position, status_label, remembered);

    uint64_t last_log = (uint64_t)(esp_timer_get_time() / 1000);
    const TickType_t period = (LOOP_MS * configTICK_RATE_HZ + 999) / 1000;
    vTaskPrioritySet(NULL, 2);
    ESP_LOGI(TAG, "Control loop ready");

    for (;;) {
        uint64_t now = (uint64_t)(esp_timer_get_time() / 1000);
        stop_message_t incoming;
        bool was_remote_stop = remote.latched;
        bool receipt_due = esp_now_stop_receive(&incoming) &&
                           remote_stop_accept(&remote, incoming, now) &&
                           incoming.kind == STOP_UPDATE;

        bool local_changed = false;
        if (stop_button_pressed_event()) {
            if (remote.latched) {
                remote_stop_press(&remote, now);
            } else {
                local_stop = !local_stop;
                local_changed = true;
            }
        }

        bool returning_to_zero = now - zero_started < STARTUP_ZERO_HOLD_MS;
        bool next_stop = returning_to_zero || local_stop || remote.latched;
        bool stop_changed = next_stop != stopped;
        if (stop_changed) {
            stopped = next_stop;
            encoder_set_state(stopped, 0);
        }

        encoder_sample_t encoder = encoder_sample();
        // Apply zero on the clear iteration even if an encoder edge has arrived.
        int next_position = stopped || stop_changed ? 0 : encoder.position;
        bool position_changed = next_position != position;
        if (stop_changed || position_changed) {
            position = next_position;
            command_servo(position, remote.latched);
        }

        // Persist remote and local stops independently, including during link loss.
        if (position_changed || local_changed || was_remote_stop != remote.latched) {
            remembered = -1;
            save_pending = !position_memory_save(position, local_stop, remote.latched);
        }

        // Acknowledge only after applying the command and saving any latch change.
        if (receipt_due && !save_pending) {
            incoming.kind = STOP_RECEIPT;
            esp_now_stop_send(incoming);
        }
        stop_message_t button;
        if (remote_stop_next_button(&remote, now, &button)) esp_now_stop_send(button);

        const char *next_label = display_status_label(&remote, now, local_stop, returning_to_zero);
        if (position_changed || next_label != status_label) {
            status_label = next_label;
            display_update(position, status_label, remembered);
        }

        if (now - last_log >= LOG_INTERVAL_MS) {
            if (save_pending) save_pending = !position_memory_save(position, local_stop, remote.latched);
            log_status(encoder, position, stopped, status_label);
            last_log = now;
        }

        vTaskDelay(period);
    }
}
