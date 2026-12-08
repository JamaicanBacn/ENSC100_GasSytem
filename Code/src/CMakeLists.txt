idf_component_register(
    SRCS "main.c" "controller.c" "remote_stop.c" "valve_route_memory.c"
    PRIV_REQUIRES esp_hw_support esp_system esp_timer local_button nvs_flash position_storage
                  servo_control wireless_stop
)
