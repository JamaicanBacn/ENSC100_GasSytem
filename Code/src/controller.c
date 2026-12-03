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
#define ENCODER_TRAVEL_DEG 360

static const char *TAG = "controller";

static void command_servo(int position)
{
    esp_err_t err = servo_set_position(position);
    if (err != ESP_OK) {
        // Require a local clear after reboot if the PWM command could not be applied.
        position_memory_save(0, true);
        ESP_ERROR_CHECK(err);
    }
}

static void log_status(encoder_sample_t encoder, int position, const char *stop_label)
{
    char estimate[24] = "uncalibrated";
    int angle = servo_angle(position);
    if (angle >= 0) snprintf(estimate, sizeof(estimate), "%d deg", angle);

    ESP_LOGI(TAG, "CLK=%d DT=%d SW=%d edges=%lu dial=%d deg servo_est=%s PWM=%d us stop=%s",
             encoder.a, encoder.b, stop_button_level(), (unsigned long)encoder.edges,
             position * ENCODER_TRAVEL_DEG / ENCODER_DETENTS_PER_REV,
             estimate, servo_pulse_us(position), stop_label ? stop_label : "OFF");
}

static const char *display_stop_label(const remote_stop_t *remote, uint64_t now, bool local_stop)
{
    if (!remote_stop_live(remote, now)) {
        return remote->snapshot.session ? "GAS LINK LOST" : "WAITING FOR GAS";
    }

    switch (remote->snapshot.phase) {
    case STOP_WARMING: return "GAS WARMING UP";
    case STOP_TEST: return "TEST STOP";
    case STOP_GAS: return "GAS - PRESS ACK";
    case STOP_ACKNOWLEDGED: return "GAS ACK - WAIT";
    case STOP_RESET_READY: return "GAS RESET READY";
    case STOP_FAULT: return "GAS SENSOR FAULT";
    case STOP_READY: return local_stop ? "EMERGENCY STOP" : NULL;
    }

    return "GAS LINK FAULT";
}

void controller_run(void)
{
    // Hold the minimum command until a live detector reports ready.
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
    bool local_stop = held_at_boot || saved_stop || memory_err != ESP_OK;
    bool save_pending = local_stop && !saved_stop && !position_memory_save(0, true);

    const uint8_t peer[6] = DETECTOR_MAC;
    esp_err_t radio_err = esp_now_stop_init(peer);
    if (radio_err != ESP_OK) ESP_LOGE(TAG, "ESP-NOW: %s", esp_err_to_name(radio_err));

    remote_stop_t remote = {0};
    bool stopped = true;
    int position = 0;
    int remembered = !local_stop && have_saved_command ? saved_position : -1;
    const char *stop_label = display_stop_label(&remote, 0, local_stop);
    encoder_set_state(true, 0);
    display_start(position, stop_label, remembered);

    uint64_t last_log = (uint64_t)(esp_timer_get_time() / 1000);
    const TickType_t period = (LOOP_MS * configTICK_RATE_HZ + 999) / 1000;
    vTaskPrioritySet(NULL, 2);
    ESP_LOGI(TAG, "Control loop ready");

    for (;;) {
        uint64_t now = (uint64_t)(esp_timer_get_time() / 1000);
        stop_message_t incoming;
        bool receipt_due = esp_now_stop_receive(&incoming) &&
                           remote_stop_accept(&remote, incoming, now) &&
                           incoming.kind == STOP_UPDATE;

        bool local_changed = false;
        if (stop_button_pressed_event() && !remote_stop_press(&remote, now)) {
            local_stop = !local_stop;
            local_changed = true;
        }

        bool next_stop = local_stop || remote_stop_inhibits(&remote, now);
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
            command_servo(position);
        }

        // Reply only after the new state has made it through the controller.
        if (receipt_due) {
            incoming.kind = STOP_RECEIPT;
            esp_now_stop_send(incoming);
        }
        stop_message_t button;
        if (remote_stop_next_button(&remote, now, &button)) esp_now_stop_send(button);

        // The gas detector owns the remote latch. Preserve the local latch
        // independently so clearing a gas alarm cannot clear a local stop.
        if (position_changed || local_changed) {
            remembered = -1;
            save_pending = !position_memory_save(position, local_stop);
        }
        const char *next_label = display_stop_label(&remote, now, local_stop);
        if (position_changed || next_label != stop_label) {
            stop_label = next_label;
            display_update(position, stop_label, remembered);
        }

        if (now - last_log >= LOG_INTERVAL_MS) {
            if (save_pending) save_pending = !position_memory_save(position, local_stop);
            log_status(encoder, position, stop_label);
            last_log = now;
        }

        vTaskDelay(period);
    }
}
