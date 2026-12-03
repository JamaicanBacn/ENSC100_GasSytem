set(gpio_driver driver)
if(EXISTS "$ENV{IDF_PATH}/components/esp_driver_gpio/CMakeLists.txt")
    set(gpio_driver esp_driver_gpio)
endif()

idf_component_register(
    SRCS "display.c" "lcd.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES ${gpio_driver} esp_rom servo_control
)
