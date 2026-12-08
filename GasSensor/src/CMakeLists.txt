set(gpio_driver driver)
if(EXISTS "$ENV{IDF_PATH}/components/esp_driver_gpio/CMakeLists.txt")
    set(gpio_driver esp_driver_gpio)
endif()

idf_component_register(
    SRCS "main.c" "gas_alarm.c" "detector_link.c"
    PRIV_REQUIRES ${gpio_driver} esp_adc esp_hw_support esp_timer esp_wifi local_button nvs_flash wireless_stop
)
