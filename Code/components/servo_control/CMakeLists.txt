idf_component_register(
    SRCS "encoder.c" "servo.c" "stop_button.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_rom
)
