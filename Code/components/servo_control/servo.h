#pragma once

#include "esp_err.h"

void servo_init(void);
esp_err_t servo_set_position(int detents);
int servo_pulse_us(int detents);
// Estimated from measured endpoint travel. Returns -1 before calibration.
int servo_angle(int detents);
