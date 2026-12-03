#pragma once

#include "stop_protocol.h"

typedef struct {
    stop_message_t snapshot;
    uint32_t last_status;
    uint32_t last_button_send;
    unsigned button_attempts;
    bool button_pending;
} remote_stop_t;

bool remote_stop_accept(remote_stop_t *remote, stop_message_t message, uint32_t now);
bool remote_stop_live(const remote_stop_t *remote, uint32_t now);
bool remote_stop_inhibits(const remote_stop_t *remote, uint32_t now);
bool remote_stop_press(remote_stop_t *remote, uint32_t now);
bool remote_stop_next_button(remote_stop_t *remote, uint32_t now, stop_message_t *message);
