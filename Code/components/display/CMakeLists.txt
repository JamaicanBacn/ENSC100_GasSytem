idf_component_register(
    SRCS "display.c" "lcd.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_rom servo_control
)
