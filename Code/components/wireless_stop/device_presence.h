#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define DEVICE_PRESENCE_MS 5000

typedef struct {
    uint8_t mac[6];
    char kind;
    uint32_t seen_ms;
    bool online;
} device_presence_t;

static inline bool device_presence_expire(device_presence_t *device, uint32_t now_ms)
{
    if (!device->online || now_ms - device->seen_ms < DEVICE_PRESENCE_MS) return false;
    device->online = false;
    return true;
}

static inline device_presence_t *device_presence_observe(device_presence_t *devices, unsigned count,
                                                        char kind, const uint8_t mac[6], uint32_t now_ms)
{
    device_presence_t *candidate = NULL;
    for (unsigned i = 0; i < count; ++i) {
        device_presence_t *device = &devices[i];
        if (device->kind == kind && !memcmp(device->mac, mac, sizeof(device->mac))) {
            candidate = device;
            break;
        }
        if (!device->online && (!candidate || !device->kind ||
                                (candidate->kind && now_ms - device->seen_ms > now_ms - candidate->seen_ms))) {
            candidate = device;
        }
    }
    if (!candidate) return NULL;
    candidate->kind = kind;
    memcpy(candidate->mac, mac, sizeof(candidate->mac));
    candidate->seen_ms = now_ms;
    candidate->online = true;
    return candidate;
}
