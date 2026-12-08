#pragma once

#include "stop_protocol.h"

typedef struct {
    stop_message_t snapshot;
    unsigned attempts;
    uint32_t last_send;
    uint32_t last_receipt;
    uint32_t applied_revision;
    bool has_receipt;
} detector_link_t;

bool detector_link_update(detector_link_t *link, stop_phase_t phase, uint32_t event);
bool detector_link_receive(detector_link_t *link, stop_message_t incoming, uint32_t now);
bool detector_link_live(const detector_link_t *link, uint32_t now);
bool detector_link_next(detector_link_t *link, uint32_t now, stop_message_t *message);
