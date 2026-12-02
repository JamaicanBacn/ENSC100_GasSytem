#pragma once

#include <stdbool.h>
#include "esp_err.h"

// Bench protocol: broadcast these four bytes on the configured Wi-Fi channel.
// Byte 3 is the switch state: 1 asserts stop, 0 reports release.
#define ESP_NOW_STOP_CHANNEL 1
#define ESP_NOW_STOP_MAGIC_0 0x45
#define ESP_NOW_STOP_MAGIC_1 0x53
#define ESP_NOW_STOP_VERSION 1
#define ESP_NOW_STOP_PACKET_SIZE 4

typedef struct {
    bool active;
    bool asserted;
} esp_now_stop_state_t;

esp_err_t esp_now_stop_init(void);
esp_now_stop_state_t esp_now_stop_poll(void);
