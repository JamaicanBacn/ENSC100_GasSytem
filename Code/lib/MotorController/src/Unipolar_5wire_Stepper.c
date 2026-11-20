#include "Unipolar_5wire_stepper.h"

/**
 * @brief Initialize the motor
 * @param motor Pointer to the motor structure
 * @param winding1 Pin for winding 1
 * @param winding2 Pin for winding 2
 * @param winding3 Pin for winding 3
 * @param winding4 Pin for winding 4
 * @return ESP_OK if successful, otherwise an error code
 */
Unipolar_5wire_stepper_motor* motor_init( uint32_t winding1, uint32_t winding2, uint32_t winding3, uint32_t winding4)
{

    Unipolar_5wire_stepper_motor *motor = (Unipolar_5wire_stepper_motor *)malloc(sizeof(Unipolar_5wire_stepper_motor));

    if( motor == NULL) {
        return ESP_ERR_NO_MEM;
    }

    motor->Position = 0;
    motor->WINDING1 = winding1;
    motor->WINDING2 = winding2;
    motor->WINDING3 = winding3;
    motor->WINDING4 = winding4;

    ESP_ERROR_CHECK(gpio_set_direction(motor->WINDING1, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(motor->WINDING2, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(motor->WINDING3, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(motor->WINDING4, GPIO_MODE_OUTPUT));

    return motor;
}

int get_motor_position(Unipolar_5wire_stepper_motor *motor) {
    return motor->Position;
}

/**
 * @brief Step the motor
 * @param motor Pointer to the motor structure
 * @param direction Direction of the step (1 for forward, -1 for backward)
 * @return ESP_OK if successful, otherwise an error code
 */
int step_motor(Unipolar_5wire_stepper_motor *motor, motor_direction direction)
{
   
    if( direction != CW && direction != CCW) {
        return ESP_ERR_INVALID_ARG;
    }

    if( direction == CW) {
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING1, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING1, 0));

            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING2, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING2, 0));

            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING3, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING3, 0));

            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING4, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING4, 0));
            motor->Position++;

    } else {
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING4, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING4, 0));

            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING3, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING3, 0));

            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING2, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING2, 0));

            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING1, 1));
            vTaskDelay(pdMS_TO_TICKS(STEPPER_DELAY_MS));
            ESP_ERROR_CHECK(gpio_set_level(motor->WINDING1, 0));

            motor->Position--;
        
    }
    return ESP_OK;
}