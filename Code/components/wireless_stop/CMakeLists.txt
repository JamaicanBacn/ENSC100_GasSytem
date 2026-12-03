idf_component_register(
    SRCS "esp_now_stop.c" "stop_protocol.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_event esp_hw_support esp_netif esp_wifi
)
