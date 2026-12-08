set(servo_drivers driver)
if(EXISTS "$ENV{IDF_PATH}/components/esp_driver_ledc/CMakeLists.txt")
    set(servo_drivers esp_driver_gpio esp_driver_ledc esp_driver_pcnt)
endif()

idf_component_register(
    SRCS "encoder.c" "servo.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES ${servo_drivers}
)
