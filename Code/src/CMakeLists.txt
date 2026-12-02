idf_component_register(
    SRCS "main.c" "controller.c" "encoder.c" "stop_button.c" "servo.c"
         "display.c" "lcd.c" "position_memory.c" "esp_now_stop.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_event esp_netif esp_rom esp_system esp_wifi nvs_flash
)
