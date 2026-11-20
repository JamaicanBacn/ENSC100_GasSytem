idf_component_register(
    REQUIRES esp_adc
    SRC_DIRS "src"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_driver_gpio
)