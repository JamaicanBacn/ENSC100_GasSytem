set(servo_drivers driver)
if(EXISTS "$ENV{IDF_PATH}/components/esp_driver_i2c/CMakeLists.txt")
    set(servo_drivers esp_driver_gpio esp_driver_i2c)
endif()

idf_component_register(
    SRCS "encoder.c" "servo.c" "stop_button.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES ${servo_drivers} esp_rom
)
