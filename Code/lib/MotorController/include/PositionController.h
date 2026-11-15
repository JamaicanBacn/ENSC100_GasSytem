


#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

#include <pthread.h>

#include "driver/adc.h"
#include "Unipolar_5wire_Stepper.h"


#define V_MAX 3.3 // maximum voltage of the potentiometer
#define V_MIN 0.0 // minimum voltage of the potentiometer

pthread_mutex_t position_mutex; // Mutex for protecting access to the position variable
pthread_t position_thread; // Thread for the position controller

typedef struct {
    int current_position; // Current position of the motor
    int target_position; // Target position of the motor
    Unipolar_5wire_stepper_motor *motor; // Pointer to the motor structure
} PositionController;


// Translates Voltage to Position
// This is a linear translation, and the values are based on the specific potentiometer and motor used in this project.
#define V_TO_POS(V)  ((int)((V - V_MIN) / (V_MAX - V_MIN) * STEPPER_STEPS_PER_REV))

// Inits the positions controller, and sets the potentiometer pin to read from
int initialize_position_controller( int PotentiometerPin);


//returns the current position of the controller
int get_controller_position();

//resets the position of the motor
int reset_position();

int validate_position(int position);

int set_position(int target_position, Unipolar_5wire_stepper_motor *motor);

void* position_controller_thread(void *arg);

#endif // POSITION_CONTROLLER_H