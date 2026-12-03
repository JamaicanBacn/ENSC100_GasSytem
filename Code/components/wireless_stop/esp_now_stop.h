#pragma once

#include "esp_err.h"
#include "stop_protocol.h"

esp_err_t esp_now_stop_init(const uint8_t peer_mac[6]);
bool esp_now_stop_receive(stop_message_t *message);
esp_err_t esp_now_stop_send(stop_message_t message);
