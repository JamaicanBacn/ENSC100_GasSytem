idf_component_register(
    SRCS "main.c" "controller.c" "remote_stop.c"
    PRIV_REQUIRES display esp_system esp_timer local_button position_storage
                  servo_control wireless_stop
)
