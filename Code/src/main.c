#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "Unipolar_5wire_stepper.h"
#include "PositionController.h"

#define POTENTIOMETER_PIN 34 // ADC1 channel 6 (GPIO34) for the potentiometer
#define ADC_CHANNEL ADC1_CHANNEL_6 // ADC1 channel 6 corresponds to GPIO34

void app_main()
{

    Unipolar_5wire_stepper_motor* motor = motor_init(5 , 18, 19, 21); // Initialize the motor with GPIO pins 18, 19, 21, and 22
    PositionController* controller = init_position_controller(POTENTIOMETER_PIN, motor); // Initialize the position controller with the potentiometer pin and motor




    while (1) {
        step_motor(motor, CW);
        vTaskDelay(pdMS_TO_TICKS(1000)); // Delay for 1 second
    }
    
}