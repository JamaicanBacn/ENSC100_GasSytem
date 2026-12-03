#pragma once

#if __has_include("servo_calibration.local.h")
#include "servo_calibration.local.h"
#else
// Approximate measured travel of this bench servo at 544–2400 us.
#define SERVO_MEASURED_TRAVEL_DEG 160
#endif

#ifndef SERVO_MIN_US
#define SERVO_MIN_US 544
#endif
#ifndef SERVO_MAX_US
#define SERVO_MAX_US 2400
#endif
#ifndef SERVO_MEASURED_TRAVEL_DEG
#define SERVO_MEASURED_TRAVEL_DEG 0
#endif

// The minimum pulse remains the zero command, including during a stop.
_Static_assert(SERVO_MIN_US > 0 && SERVO_MAX_US > SERVO_MIN_US,
               "Servo calibration needs increasing, positive pulse endpoints");
_Static_assert(SERVO_MEASURED_TRAVEL_DEG >= 0, "Measured servo travel cannot be negative");
