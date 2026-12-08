#include "controller.h"
#include <stdio.h>
#include <string.h>
#include "dashboard_bridge.h"
#include "encoder.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now_stop.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "network_peers.h"
#include "nvs.h"
#include "position.h"
#include "position_memory.h"
#include "remote_stop.h"
#include "servo.h"
#include "stop_button.h"
#include "valve_route_memory.h"

#define LOOP_MS 10
#define LOG_INTERVAL_MS 1000
#define STARTUP_ZERO_HOLD_MS 1000
#define STOP_STEP_MS 50  // About one second for the full bench travel.
#define ENCODER_TRAVEL_DEG 360

static const char *TAG = "controller";

static void log_status(unsigned output, encoder_sample_t encoder, int position, bool stopped,
                       const char *status_label)
{
    char estimate[24] = "uncalibrated";
    int angle = servo_angle(position);
    if (angle >= 0) snprintf(estimate, sizeof(estimate), "%d deg", angle);

    ESP_LOGI(TAG, "Output %u: CLK=%d DT=%d SW=%d edges=%lu dial=%d deg servo_est=%s PWM=%d us stop=%s",
             output, encoder.a, encoder.b, stop_button_level(), (unsigned long)encoder.edges,
             position * ENCODER_TRAVEL_DEG / ENCODER_DETENTS_PER_REV,
             estimate, servo_pulse_us(position), stopped ? status_label : "OFF");
}

static const char *controller_status_label(const remote_stop_t *remote, uint64_t now,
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

typedef struct {
    remote_stop_t remote;
    uint64_t last_stop_step;
    int position;
    bool receipt_pending;
    bool stopped;
    bool online;
    bool overridden;
    bool routing_fault;
    valve_sensor_t sensor;
    const char *status_label;
} servo_output_t;

static void report_route(const uint8_t station[6], unsigned output, valve_sensor_t sensor,
                         uint32_t request, valve_route_result_t result)
{
    valve_route_t route = {.output = output, .sensor = sensor, .request = request, .result = result};
    memcpy(route.motor, station, sizeof(route.motor));
    dashboard_bridge_report_route(route);
}

static void apply_route(servo_output_t *motor, valve_route_t route, const uint8_t station[6])
{
    valve_route_result_t result = VALVE_ROUTE_APPLIED;
    if (!motor) {
        result = VALVE_ROUTE_INVALID_OUTPUT;
    } else if (motor->routing_fault || !valve_sensor_equal(motor->sensor, route.sensor)) {
        if (motor->remote.latched) {
            result = VALVE_ROUTE_STOP_LATCHED;
        } else if (valve_route_save(route.output, route.sensor) != ESP_OK) {
            result = VALVE_ROUTE_SAVE_FAILED;
        } else {
            motor->sensor = route.sensor;
            motor->remote = (remote_stop_t){0};
            motor->receipt_pending = false;
            motor->overridden = true;
            motor->routing_fault = false;
        }
    }
    report_route(station, route.output, motor ? motor->sensor : (valve_sensor_t){0}, route.request, result);
}

static bool motor_waiting_for_sensor(const servo_output_t *motor, uint64_t now)
{
    return motor->overridden && valve_has_mac(motor->sensor.mac) &&
           (!remote_stop_live(&motor->remote, now) || motor->remote.snapshot.phase == STOP_WARMING);
}

static bool motor_closing(const servo_output_t *motor)
{
    return motor->stopped && motor->position > 0;
}

static motor_state_t motor_report_state(const servo_output_t *motor, bool waiting_for_sensor,
                                        bool local_stop, bool returning_to_zero)
{
    if (motor_closing(motor)) return MOTOR_STATE_HOMING;
    if (motor->routing_fault) return MOTOR_STATE_ROUTING_FAULT;
    if (motor->remote.latched) return MOTOR_STATE_SENSOR_STOP;
    if (local_stop) return MOTOR_STATE_LOCAL_STOP;
    if (returning_to_zero) return MOTOR_STATE_HOMING;
    if (waiting_for_sensor) return MOTOR_STATE_WAITING_FOR_DETECTOR;
    if (motor->overridden && !valve_has_mac(motor->sensor.mac)) return MOTOR_STATE_MONITOR_ONLY;
    return MOTOR_STATE_READY;
}

void controller_run(void)
{
    uint8_t station[6];
    ESP_ERROR_CHECK(esp_read_mac(station, ESP_MAC_WIFI_STA));

    uint8_t peers[STOP_ROUTE_COUNT][6] = {0};
    unsigned outputs = 0;
    bool assigned_routes[STOP_ROUTE_COUNT] = {0};
    unsigned motor_count = 0;
    stop_route_t primary = STOP_ROUTE_LEGACY;
    bool routed = network_has_sensor_routes();
    for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
        const network_route_t *mapping = &network_routes[route];
        bool assigned = route == STOP_ROUTE_LEGACY ? !routed
                         : routed && memcmp(mapping->servo, station, sizeof(station)) == 0;
        if (!assigned) continue;
        unsigned output_bit = 1U << mapping->output;
        if (outputs & output_bit) {
            ESP_LOGE(TAG, "Servo output %u assigned more than once", mapping->output);
            return;
        }
        outputs |= output_bit;
        assigned_routes[route] = true;
        if (motor_count++ == 0) primary = route;
        memcpy(peers[route], mapping->detector, sizeof(peers[route]));
    }

    esp_err_t bridge_err = dashboard_bridge_start(station);
    if (bridge_err != ESP_OK) ESP_LOGE(TAG, "Dashboard: %s", esp_err_to_name(bridge_err));
    esp_err_t radio_err = esp_now_stop_init(motor_count ? peers : NULL,
                                           bridge_err == ESP_OK ? dashboard_bridge_receive : NULL);
    if (radio_err != ESP_OK) ESP_LOGE(TAG, "ESP-NOW: %s", esp_err_to_name(radio_err));
    if (!motor_count) {
        ESP_LOGE(TAG, "No servo output assigned to this station MAC");
        return;
    }

    if (radio_err == ESP_OK && bridge_err == ESP_OK) {
        esp_err_t broadcast_err = dashboard_bridge_enable_motor_broadcast();
        if (broadcast_err != ESP_OK) ESP_LOGE(TAG, "Motor telemetry: %s", esp_err_to_name(broadcast_err));
    }
    for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
        if (assigned_routes[route]) {
            dashboard_bridge_update_motor((motor_report_t){.output = network_routes[route].output,
                .state = MOTOR_STATE_DRIVER_UNAVAILABLE});
        }
    }
    servo_output_t motors[STOP_ROUTE_COUNT] = {0};
    encoder_init();
    position_record_t saved;
    esp_err_t memory_err = position_memory_init(&saved);
    if (memory_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS load failed: %s", esp_err_to_name(memory_err));
    }
    for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
        if (!assigned_routes[route]) continue;
        servo_output_t *motor = &motors[route];
        unsigned output = network_routes[route].output;
        valve_sensor_t saved_sensor;
        esp_err_t route_err = valve_route_load(output, &saved_sensor);
        motor->overridden = route_err == ESP_OK;
        motor->routing_fault = route_err != ESP_OK && route_err != ESP_ERR_NVS_NOT_FOUND;
        if (motor->overridden) {
            motor->sensor = saved_sensor;
        } else if (valve_has_mac(peers[route])) {
            memcpy(motor->sensor.mac, peers[route], sizeof(motor->sensor.mac));
            motor->sensor.channel = route;
        }
        report_route(station, output, motor->sensor, 0, VALVE_ROUTE_CURRENT);
    }
    servo_init(outputs);
    bool local_stop = stop_button_init();
    bool save_pending = false;
    for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
        unsigned output = network_routes[route].output;
        if (!assigned_routes[route]) continue;
        ESP_ERROR_CHECK(servo_set_position(output, 0));
        motors[route].stopped = true;
        dashboard_bridge_update_motor((motor_report_t){.output = output,
            .flags = MOTOR_DRIVER_READY | MOTOR_STOPPED, .pulse_us = servo_pulse_us(0),
            .state = MOTOR_STATE_HOMING});
    }
    const uint64_t zero_started = (uint64_t)(esp_timer_get_time() / 1000);
    bool dial_blocked = true;
    encoder_set_state(true, 0);
    // A detector may have sent snapshots during initialization.
    stop_message_t queued;
    while (esp_now_stop_receive(&queued)) {}
    valve_event_t event;
    while (dashboard_bridge_next_valve_event(&event)) {}

    uint64_t last_log = (uint64_t)(esp_timer_get_time() / 1000);
    int last_dial = 0;
    const TickType_t period = (LOOP_MS * configTICK_RATE_HZ + 999) / 1000;
    vTaskPrioritySet(NULL, 2);
    ESP_LOGI(TAG, "Control loop ready");

    for (;;) {
        uint64_t now = (uint64_t)(esp_timer_get_time() / 1000);
        stop_message_t incoming;
        while (esp_now_stop_receive(&incoming)) {
            if (!motors[incoming.route].overridden &&
                remote_stop_accept(&motors[incoming.route].remote, incoming, now)) {
                motors[incoming.route].receipt_pending = true;
            }
        }

        // Evaluate the direct detector reports before changing any route from the web.
        valve_route_t assignments[STOP_ROUTE_COUNT];
        unsigned assignment_count = 0;
        while (dashboard_bridge_next_valve_event(&event)) {
            if (event.assignment) {
                if (assignment_count < STOP_ROUTE_COUNT) assignments[assignment_count++] = event.data.route;
                continue;
            }
            for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
                servo_output_t *motor = &motors[route];
                if (motor->overridden && motor->sensor.channel == event.data.alarm.route &&
                    !memcmp(motor->sensor.mac, event.sender, sizeof(motor->sensor.mac))) {
                    remote_stop_accept(&motor->remote, event.data.alarm, now);
                }
            }
        }
        for (unsigned i = 0; i < assignment_count; ++i) {
            valve_route_t command = assignments[i];
            servo_output_t *target = NULL;
            for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
                if (assigned_routes[route] && network_routes[route].output == command.output) {
                    target = &motors[route];
                    break;
                }
            }
            apply_route(target, command, station);
        }

        bool pressed = stop_button_pressed_event();
        unsigned alarm_count = 0;
        for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
            servo_output_t *motor = &motors[route];
            bool live = remote_stop_live(&motor->remote, now);
            if (live != motor->online) {
                motor->online = live;
                ESP_LOGI(TAG, "%s (route %u)", live ? "Detector link up" : "Detector link lost",
                         (unsigned)route);
            }
            if (motor->remote.latched) {
                ++alarm_count;
                if (pressed && !motor->overridden) remote_stop_press(&motor->remote, now);
            } else if (assigned_routes[route] &&
                       (motor_closing(motor) || motor->routing_fault || motor_waiting_for_sensor(motor, now))) {
                ++alarm_count;
            }
        }
        if (pressed && alarm_count == 0) local_stop = !local_stop;

        bool returning_to_zero = now - zero_started < STARTUP_ZERO_HOLD_MS;
        bool stop_all = returning_to_zero || local_stop;
        bool next_blocked = stop_all || alarm_count == motor_count;
        if (next_blocked != dial_blocked) {
            dial_blocked = next_blocked;
            encoder_set_state(dial_blocked, 0);
        }
        encoder_sample_t encoder = encoder_sample();
        bool dial_changed = encoder.position != last_dial;
        last_dial = encoder.position;

        bool log_due = now - last_log >= LOG_INTERVAL_MS;
        for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
            if (!assigned_routes[route]) continue;
            servo_output_t *motor = &motors[route];
            bool waiting_for_sensor = motor_waiting_for_sensor(motor, now);
            bool was_closing = motor_closing(motor);
            bool stopped = stop_all || motor->remote.latched || motor->routing_fault ||
                           waiting_for_sensor || was_closing;
            bool stop_changed = stopped != motor->stopped;
            int position = motor->position;
            if (stopped) {
                if (position > 0 && (stop_changed || now - motor->last_stop_step >= STOP_STEP_MS)) {
                    --position;
                    motor->last_stop_step = now;
                }
            } else if (stop_changed) {
                position = 0;
            } else if (motor_count == 1 || dial_changed) {
                position = encoder.position;
            }

            bool moved = position != motor->position;
            unsigned output = network_routes[route].output;
            if (moved || stop_changed) ESP_ERROR_CHECK(servo_set_position(output, position));
            motor->position = position;
            motor->stopped = stopped;

            // Confirm a stop after the final zero command reaches the PWM driver.
            if (motor->receipt_pending && !motor_closing(motor)) {
                stop_message_t receipt = motor->remote.snapshot;
                receipt.kind = STOP_RECEIPT;
                esp_now_stop_send(receipt);
                motor->receipt_pending = false;
            }
            stop_message_t button;
            if (remote_stop_next_button(&motor->remote, now, &button)) esp_now_stop_send(button);

            if (moved && !motor_closing(motor) && route == primary && memory_err == ESP_OK) {
                save_pending = !position_memory_save(position);
            }

            const char *status = controller_status_label(&motor->remote, now, local_stop, returning_to_zero);
            if (motor->routing_fault) status = "STOP - ROUTING STORAGE";
            else if (waiting_for_sensor && !motor->remote.latched) status = "STOP - WAITING FOR SENSOR";
            else if (!stopped && motor->overridden && !valve_has_mac(motor->sensor.mac)) status = "MONITOR ONLY";
            if (motor->status_label != status) {
                ESP_LOGI(TAG, "Output %u status: %s", output, status ? status : "READY");
                motor->status_label = status;
            }
            if (log_due) {
                log_status(output, encoder, position, stopped, status);
            }
            if (log_due || stop_changed || was_closing != motor_closing(motor)) {
                dashboard_bridge_update_motor((motor_report_t){.output = output,
                    .flags = MOTOR_DRIVER_READY | (stopped ? MOTOR_STOPPED : 0) |
                             (motor->online ? MOTOR_DETECTOR_ONLINE : 0),
                    .pulse_us = servo_pulse_us(position),
                    .state = motor_report_state(motor, waiting_for_sensor, local_stop, returning_to_zero)});
            }
        }
        if (log_due) {
            if (save_pending && !motor_closing(&motors[primary])) {
                save_pending = !position_memory_save(motors[primary].position);
            }
            last_log = now;
        }

        vTaskDelay(period);
    }
}
