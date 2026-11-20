


#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

#include <pthread.h>

#include "Unipolar_5wire_Stepper.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/gpio.h"

extern pthread_mutex_t position_mutex; // Mutex for protecting access to the position variable
extern pthread_t position_thread; // Thread for the position controller

typedef struct{
    int ADC_CHANNEL; // ADC channel for the potentiometer
} ADC_Config; // Structure to hold ADC configuration

typedef struct {

    ADC_Config ADC; // ADC configuration

    int current_position; // Current position of the motor
    int target_position; // Target position of the motor
    Unipolar_5wire_stepper_motor *motor; // Pointer to the motor structure
} PositionController;


// Translates Voltage to Position
// This is a linear translation, and the values are based on the specific potentiometer and motor used in this project.

// Inits the positions controller, and sets the potentiometer pin to read from
PositionController* init_position_controller( int PotentiometerPin , Unipolar_5wire_stepper_motor *motor);

//returns the current position of the controller
int get_controller_position( PositionController *controller );

//resets the position of the motor
int reset_position();

int validate_position(int position);

int set_position(int target_position, PositionController *controller);

void* position_controller_thread(void *arg);

#endif // POSITION_CONTROLLER_H