#pragma once

#if __has_include("network_peers.local.h")
#include "network_peers.local.h"
#endif

// The local header supplies the two station MACs. A missing peer keeps the
// servo inhibited.
#ifndef DETECTOR_MAC
#define DETECTOR_MAC {0, 0, 0, 0, 0, 0}
#endif
#ifndef SERVO_MAC
#define SERVO_MAC    {0, 0, 0, 0, 0, 0}
#endif
