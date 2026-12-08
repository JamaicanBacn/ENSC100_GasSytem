#include "dashboard_bridge.h"
#include "esp_now_stop.h"

void app_main(void)
{
    ESP_ERROR_CHECK(dashboard_bridge_start(NULL));
    ESP_ERROR_CHECK(esp_now_stop_init(NULL, dashboard_bridge_receive));
    ESP_ERROR_CHECK(dashboard_bridge_enable_motor_broadcast());
}
