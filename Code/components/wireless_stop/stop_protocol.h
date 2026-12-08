#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STOP_LINK_CHANNEL 1
#define STOP_HEARTBEAT_MS 1000
#define STOP_LINK_TIMEOUT_MS 3500
#define STOP_RETRY_MS 150
#define STOP_MAX_ATTEMPTS 4
#define STOP_PACKET_SIZE 17

typedef enum {
    STOP_WARMING,
    STOP_READY,
    STOP_TEST,
    STOP_GAS,
    STOP_ACKNOWLEDGED,
    STOP_RESET_READY,
    STOP_FAULT,
} stop_phase_t;

typedef enum {
    STOP_STATUS = 1, // Periodic snapshot with a receipt for link status.
    STOP_UPDATE,     // Changed snapshot. A receipt confirms it was applied.
    STOP_RECEIPT,
    STOP_BUTTON,     // One operator press scoped to the snapshot they saw.
} stop_kind_t;

typedef enum {
    STOP_ROUTE_LEGACY,
    STOP_ROUTE_MQ2,
    STOP_ROUTE_MQ5,
    STOP_ROUTE_COUNT,
} stop_route_t;

typedef struct {
    stop_kind_t kind;
    stop_phase_t phase;
    uint32_t session;    // Detector boot counter.
    uint32_t revision;   // Changes each time the detector state changes.
    uint32_t event;      // Identifies the alarm through acknowledgment and reset.
    stop_route_t route;
} stop_message_t;

bool stop_phase_has_button_action(stop_phase_t phase);
bool stop_same_snapshot(stop_message_t left, stop_message_t right);
bool stop_newer_snapshot(stop_message_t incoming, stop_message_t current);
void stop_encode(stop_message_t message, uint8_t packet[STOP_PACKET_SIZE]);
bool stop_decode(const uint8_t *packet, size_t size, stop_message_t *message);
