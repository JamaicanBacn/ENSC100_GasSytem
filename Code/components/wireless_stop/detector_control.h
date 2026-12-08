#pragma once

#include "valve_routing.h"

#define DETECTOR_CONTROL_SIZE 15

typedef struct {
    uint8_t mac[6];
    uint32_t request;
    bool enabled;
    uint8_t alarm_channels;
} detector_control_t;

static inline void detector_control_encode(detector_control_t control, bool status,
                                           uint8_t bytes[DETECTOR_CONTROL_SIZE])
{
    bytes[0] = 'D';
    bytes[1] = status ? 'S' : 'C';
    bytes[2] = 1;
    bytes[3] = control.enabled;
    bytes[4] = control.alarm_channels;
    memcpy(bytes + 5, control.mac, sizeof(control.mac));
    for (unsigned i = 0; i < 4; ++i) bytes[11 + i] = (uint8_t)(control.request >> (8 * i));
}

static inline bool detector_control_decode(const uint8_t *bytes, size_t size, bool status,
                                           detector_control_t *control)
{
    if (size != DETECTOR_CONTROL_SIZE || bytes[0] != 'D' || bytes[1] != (status ? 'S' : 'C') ||
        bytes[2] != 1 || bytes[3] > 1 || bytes[4] > (status ? 3 : 0)) return false;
    *control = (detector_control_t){.enabled = bytes[3], .alarm_channels = bytes[4]};
    memcpy(control->mac, bytes + 5, sizeof(control->mac));
    for (unsigned i = 0; i < 4; ++i) control->request |= (uint32_t)bytes[11 + i] << (8 * i);
    return valve_has_mac(control->mac) && (status || control->request);
}
