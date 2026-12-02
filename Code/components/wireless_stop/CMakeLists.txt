idf_component_register(
    SRCS "esp_now_stop.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_event esp_netif esp_wifi
)
