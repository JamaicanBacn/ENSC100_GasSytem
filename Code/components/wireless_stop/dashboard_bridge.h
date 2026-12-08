#pragma once

#include "esp_err.h"
#include "sensor_telemetry.h"
#include "valve_routing.h"

typedef struct {
    bool assignment;
    uint8_t sender[6];
    union {
        valve_route_t route;
        stop_message_t alarm;
    } data;
} valve_event_t;

esp_err_t dashboard_bridge_start(const uint8_t motor_mac[6]);
void dashboard_bridge_receive(const uint8_t sender[6], const uint8_t *data, size_t size);
esp_err_t dashboard_bridge_enable_motor_broadcast(void);
void dashboard_bridge_update_motor(motor_report_t report);
bool dashboard_bridge_next_valve_event(valve_event_t *event);
void dashboard_bridge_report_route(valve_route_t route);
