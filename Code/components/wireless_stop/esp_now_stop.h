#pragma once

#include "esp_err.h"
#include "stop_protocol.h"

typedef void (*esp_now_telemetry_handler_t)(const uint8_t sender[6], const uint8_t *data, size_t size);

// Null or all-zero entries leave a route disconnected.
esp_err_t esp_now_stop_init(const uint8_t peers[STOP_ROUTE_COUNT][6],
                            esp_now_telemetry_handler_t telemetry_handler);
bool esp_now_stop_receive(stop_message_t *message);
esp_err_t esp_now_stop_send(stop_message_t message);
