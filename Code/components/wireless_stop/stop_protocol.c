#include "stop_protocol.h"

#define MAGIC_0 0x45
#define MAGIC_1 0x53
#define PROTOCOL_VERSION 2
#define ROUTED_VERSION 3

bool stop_phase_has_button_action(stop_phase_t phase)
{
    return phase >= STOP_TEST && phase <= STOP_RESET_READY;
}

bool stop_same_snapshot(stop_message_t left, stop_message_t right)
{
    return left.session == right.session && left.revision == right.revision &&
           left.event == right.event && left.phase == right.phase && left.route == right.route;
}

static bool counter_is_newer(uint32_t incoming, uint32_t current)
{
    uint32_t advance = incoming - current;
    return advance != 0 && advance < UINT32_C(0x80000000);
}

bool stop_newer_snapshot(stop_message_t incoming, stop_message_t current)
{
    if (current.session == 0) return true;
    if (incoming.session != current.session) {
        return counter_is_newer(incoming.session, current.session);
    }
    return counter_is_newer(incoming.revision, current.revision);
}

static void write_u32(uint8_t *bytes, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) {
        bytes[i] = (uint8_t)(value >> (8 * i));
    }
}

static uint32_t read_u32(const uint8_t *bytes)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < 4; ++i) {
        value |= (uint32_t)bytes[i] << (8 * i);
    }
    return value;
}

void stop_encode(stop_message_t message, uint8_t packet[STOP_PACKET_SIZE])
{
    packet[0] = MAGIC_0;
    packet[1] = MAGIC_1;
    packet[2] = message.route == STOP_ROUTE_LEGACY ? PROTOCOL_VERSION : ROUTED_VERSION;
    packet[3] = (uint8_t)message.kind;
    packet[4] = (uint8_t)message.phase | ((uint8_t)message.route << 4);
    write_u32(packet + 5, message.session);
    write_u32(packet + 9, message.revision);
    write_u32(packet + 13, message.event);
}

bool stop_decode(const uint8_t *packet, size_t size, stop_message_t *message)
{
    if (!packet || size != STOP_PACKET_SIZE || packet[0] != MAGIC_0 ||
        packet[1] != MAGIC_1 || packet[3] < STOP_STATUS || packet[3] > STOP_BUTTON) {
        return false;
    }

    unsigned route = packet[4] >> 4;
    unsigned phase = packet[4] & 0x0f;
    if (phase > STOP_FAULT || route >= STOP_ROUTE_COUNT ||
        packet[2] != (route == STOP_ROUTE_LEGACY ? PROTOCOL_VERSION : ROUTED_VERSION)) return false;

    stop_message_t decoded = {
        .kind = (stop_kind_t)packet[3],
        .phase = (stop_phase_t)phase,
        .session = read_u32(packet + 5),
        .revision = read_u32(packet + 9),
        .event = read_u32(packet + 13),
        .route = (stop_route_t)route,
    };
    if (decoded.session == 0 || decoded.revision == 0 ||
        (stop_phase_has_button_action(decoded.phase) && decoded.event == 0)) {
        return false;
    }

    *message = decoded;
    return true;
}
