#pragma once

#include "stop_protocol.h"

typedef struct {
    stop_message_t snapshot;
    uint64_t last_status;
    uint64_t last_button_send;
    unsigned button_attempts;
    bool button_pending;
} remote_stop_t;

bool remote_stop_accept(remote_stop_t *remote, stop_message_t message, uint64_t now);
bool remote_stop_live(const remote_stop_t *remote, uint64_t now);
bool remote_stop_inhibits(const remote_stop_t *remote, uint64_t now);
bool remote_stop_press(remote_stop_t *remote, uint64_t now);
bool remote_stop_next_button(remote_stop_t *remote, uint64_t now, stop_message_t *message);
