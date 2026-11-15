#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "Unipolar_5wire_stepper.h"



void app_main()
{
    struct Unipolar_5wire_stepper_motor motor;
    motor_init(&motor, GPIO_NUM_18, GPIO_NUM_19, GPIO_NUM_21, GPIO_NUM_22);


    while (1) {
        step_motor(&motor, 1, CW);
        vTaskDelay(pdMS_TO_TICKS(1000)); // Delay for 1 second
    }
}