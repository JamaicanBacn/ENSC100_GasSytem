#pragma once

void servo_init(void);
void servo_set_position(int detents);
int servo_pulse_us(int detents);
int servo_angle(int detents);
