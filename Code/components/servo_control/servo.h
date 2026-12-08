#pragma once

#include "esp_err.h"

void servo_init(unsigned outputs);
esp_err_t servo_set_position(unsigned output, int detents);
int servo_pulse_us(int detents);
// Estimated from measured endpoint travel. Returns -1 before calibration.
int servo_angle(int detents);
