idf_component_register(
    SRCS "main.c" "controller.c"
    PRIV_REQUIRES display esp_system position_storage servo_control
)
