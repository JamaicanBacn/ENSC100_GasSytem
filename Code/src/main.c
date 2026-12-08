#include "controller.h"
#include "encoder.h"
#include "esp_log.h"
#include "esp_system.h"

void app_main(void)
{
    esp_reset_reason_t reset_reason = esp_reset_reason();
    ESP_LOGI("main", "Boot: ESP32 bench controller; reset reason=%d", (int)reset_reason);
    if (reset_reason == ESP_RST_BROWNOUT) {
        ESP_LOGW("main", "Brownout reset detected: check power supply");
    }

    encoder_start_input_monitor();
    controller_run();
}
