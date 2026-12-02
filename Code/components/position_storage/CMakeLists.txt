idf_component_register(
    SRCS "position_memory.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES nvs_flash servo_control
)
