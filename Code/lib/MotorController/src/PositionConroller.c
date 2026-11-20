#include "PositionController.h"




PositionController* init_position_controller(int ADC_CHANNEL , Unipolar_5wire_stepper_motor *motor) {
 

    PositionController *controller = (PositionController *)malloc(sizeof(PositionController));

     // Handle used to access our ADC unit.
    adc_oneshot_unit_handle_t adc_handle;

    // Select ADC1.
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(&unit_config, &adc_handle)
    );

    // Configure the input range and resolution.
    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            ADC_CHANNEL,       
            &channel_config
        )
    ); 


    controller->ADC.ADC_CHANNEL = ADC_CHANNEL;
    controller->motor = motor;

    return controller;

}

int get_controller_position( PositionController *controller ) {
    pthread_mutex_lock(&position_mutex);
    
    ESP_ERROR_CHECK(adc_oneshot_read(
        ADC_UNIT_1,
        controller->ADC.ADC_CHANNEL,
        &controller->current_position
    ));
    
    pthread_mutex_unlock(&position_mutex);
    return controller->current_position;
}

int validate_position(int position) {
    if (position < 0 || position >= STEPPER_STEPS_PER_REV) {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

int set_position(int target_position, PositionController *controller) {
    

    int position = get_controller_position(controller);

    
    return ESP_OK;
}