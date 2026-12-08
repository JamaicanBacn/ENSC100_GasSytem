#pragma once

#include "stop_protocol.h"
#include <string.h>

#define VALVE_ROUTE_SIZE 24
#define VALVE_ALARM_SIZE (STOP_PACKET_SIZE + 1)

typedef struct {
    uint8_t mac[6];
    uint8_t channel;
} valve_sensor_t;

typedef enum {
    VALVE_ROUTE_CURRENT,
    VALVE_ROUTE_APPLIED,
    VALVE_ROUTE_STOP_LATCHED,
    VALVE_ROUTE_SAVE_FAILED,
    VALVE_ROUTE_INVALID_OUTPUT,
} valve_route_result_t;

typedef struct {
    uint8_t motor[6];
    valve_sensor_t sensor;
    uint8_t output;
    uint32_t request;
    valve_route_result_t result;
} valve_route_t;

static inline bool valve_has_mac(const uint8_t mac[6])
{
    const uint8_t zero[6] = {0};
    return !(mac[0] & 1) && memcmp(mac, zero, sizeof(zero)) != 0;
}

static inline bool valve_sensor_equal(valve_sensor_t first, valve_sensor_t second)
{
    return first.channel == second.channel && !memcmp(first.mac, second.mac, sizeof(first.mac));
}

static inline bool valve_sensor_valid(valve_sensor_t sensor, bool allow_legacy)
{
    const uint8_t zero[6] = {0};
    if (!memcmp(sensor.mac, zero, sizeof(zero))) return sensor.channel == 0;
    return valve_has_mac(sensor.mac) && sensor.channel < STOP_ROUTE_COUNT &&
           (allow_legacy || sensor.channel >= STOP_ROUTE_MQ2);
}

static inline void valve_route_encode(valve_route_t route, bool status, uint8_t bytes[VALVE_ROUTE_SIZE])
{
    bytes[0] = 'V';
    bytes[1] = status ? 'S' : 'C';
    bytes[2] = 1;
    bytes[3] = route.output;
    memcpy(bytes + 4, route.motor, sizeof(route.motor));
    memcpy(bytes + 10, route.sensor.mac, sizeof(route.sensor.mac));
    bytes[16] = route.sensor.channel;
    bytes[17] = route.result;
    bytes[18] = bytes[19] = 0;
    for (unsigned i = 0; i < 4; ++i) bytes[20 + i] = (uint8_t)(route.request >> (8 * i));
}

static inline bool valve_route_decode(const uint8_t *bytes, size_t size, bool status, valve_route_t *route)
{
    if (size != VALVE_ROUTE_SIZE || bytes[0] != 'V' || bytes[1] != (status ? 'S' : 'C') ||
        bytes[2] != 1 || bytes[3] >= 16 || bytes[17] > VALVE_ROUTE_INVALID_OUTPUT ||
        bytes[18] || bytes[19] || (!status && bytes[17] != VALVE_ROUTE_CURRENT)) return false;
    *route = (valve_route_t){.output = bytes[3], .result = bytes[17]};
    memcpy(route->motor, bytes + 4, sizeof(route->motor));
    memcpy(route->sensor.mac, bytes + 10, sizeof(route->sensor.mac));
    route->sensor.channel = bytes[16];
    for (unsigned i = 0; i < 4; ++i) route->request |= (uint32_t)bytes[20 + i] << (8 * i);
    return valve_has_mac(route->motor) && valve_sensor_valid(route->sensor, status) &&
           ((status && route->result == VALVE_ROUTE_CURRENT) == (route->request == 0));
}

static inline bool valve_alarm_decode(const uint8_t *bytes, size_t size, stop_message_t *alarm)
{
    return size == VALVE_ALARM_SIZE && bytes[0] == 'A' &&
           stop_decode(bytes + 1, size - 1, alarm) && alarm->kind == STOP_STATUS;
}
