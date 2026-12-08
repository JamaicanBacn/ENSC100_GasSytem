#pragma once

#include <string.h>
#include "stop_protocol.h"

#if !defined(NETWORK_PEERS_FROM_BUILD) && __has_include("network_peers.local.h")
#include "network_peers.local.h"
#endif

// The local header supplies the two station MACs for remote stop commands.
#ifndef DETECTOR_MAC
#define DETECTOR_MAC {0, 0, 0, 0, 0, 0}
#endif
#ifndef SERVO_MAC
#define SERVO_MAC    {0, 0, 0, 0, 0, 0}
#endif

// The USB-connected servo can also administer other motor controllers.
#ifndef ROUTING_HUB_MAC
#define ROUTING_HUB_MAC SERVO_MAC
#endif

#ifndef MQ2_DETECTOR_MAC
#define MQ2_DETECTOR_MAC DETECTOR_MAC
#endif
#ifndef MQ5_DETECTOR_MAC
#define MQ5_DETECTOR_MAC DETECTOR_MAC
#endif
#ifndef MQ2_SERVO_MAC
#define MQ2_SERVO_MAC {0, 0, 0, 0, 0, 0}
#endif
#ifndef MQ5_SERVO_MAC
#define MQ5_SERVO_MAC {0, 0, 0, 0, 0, 0}
#endif
#ifndef MQ2_SERVO_OUTPUT
#define MQ2_SERVO_OUTPUT 0
#endif
#ifndef MQ5_SERVO_OUTPUT
#define MQ5_SERVO_OUTPUT 1
#endif

_Static_assert(MQ2_SERVO_OUTPUT >= 0 && MQ2_SERVO_OUTPUT < 16, "Invalid MQ-2 output");
_Static_assert(MQ5_SERVO_OUTPUT >= 0 && MQ5_SERVO_OUTPUT < 16, "Invalid MQ-5 output");

typedef struct {
    uint8_t detector[6];
    uint8_t servo[6];
    unsigned output;
} network_route_t;

static const network_route_t network_routes[STOP_ROUTE_COUNT] = {
    [STOP_ROUTE_LEGACY] = {DETECTOR_MAC, SERVO_MAC, 1},
    [STOP_ROUTE_MQ2] = {MQ2_DETECTOR_MAC, MQ2_SERVO_MAC, MQ2_SERVO_OUTPUT},
    [STOP_ROUTE_MQ5] = {MQ5_DETECTOR_MAC, MQ5_SERVO_MAC, MQ5_SERVO_OUTPUT},
};

static inline bool network_has_mac(const uint8_t mac[6])
{
    const uint8_t unset[6] = {0};
    return memcmp(mac, unset, sizeof(unset)) != 0;
}

static inline bool network_has_sensor_routes(void)
{
    return network_has_mac(network_routes[STOP_ROUTE_MQ2].servo) ||
           network_has_mac(network_routes[STOP_ROUTE_MQ5].servo);
}
