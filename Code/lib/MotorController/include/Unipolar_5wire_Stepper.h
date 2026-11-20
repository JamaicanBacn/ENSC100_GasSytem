#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdlib.h>
#include "driver/gpio.h"

#ifndef UNIPOLAR_5WIRE_STEPPER_H
#define UNIPOLAR_5WIRE_STEPPER_H

#define STEPPER_DELAY_MS 2 // delay between steps in milliseconds
#define STEPPER_STEPS_PER_REV 2048 // number of steps per revolution


typedef struct {
    
    int Position; // current position of the motor

    uint32_t WINDING1; // pin for winding 1
    uint32_t WINDING2; // pin for winding 2
    uint32_t WINDING3; // pin for winding 3
    uint32_t WINDING4; // pin for winding 4

} Unipolar_5wire_stepper_motor;

typedef enum {

    CW = 1,
    CCW = -1

} motor_direction;

/**
 * brief Initialize the motor
 * param motor Pointer to the motor structure
 * param winding1 Pin for winding 1
 * param winding2 Pin for winding 2
 * param winding3 Pin for winding 3
 * param winding4 Pin for winding 4
 * return ESP_OK if successful, otherwise an error code
 */

Unipolar_5wire_stepper_motor* motor_init( uint32_t winding1, uint32_t winding2, uint32_t winding3, uint32_t winding4);


int get_motor_position(Unipolar_5wire_stepper_motor *motor);


int step_motor(Unipolar_5wire_stepper_motor *motor, motor_direction direction);

#endif // UNIPOLAR_5WIRE_STEPPER_H