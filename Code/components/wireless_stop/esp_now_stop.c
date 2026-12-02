#include "esp_now_stop.h"
#include <stddef.h>
#include <stdint.h>
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"

static portMUX_TYPE stop_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_now_stop_state_t stop_state;

#if ESP_IDF_VERSION_MAJOR >= 5
static void receive_stop(const esp_now_recv_info_t *sender,
                         const uint8_t *data, int length)
#else
static void receive_stop(const uint8_t *sender, const uint8_t *data, int length)
#endif
{
    (void)sender;
    if (data == NULL || length != ESP_NOW_STOP_PACKET_SIZE ||
        data[0] != ESP_NOW_STOP_MAGIC_0 || data[1] != ESP_NOW_STOP_MAGIC_1 ||
        data[2] != ESP_NOW_STOP_VERSION || data[3] > 1) {
        return;
    }

    // Wi-Fi callbacks run in a separate task. Preserve every assertion until
    // the controller observes it, even if a release arrives first.
    portENTER_CRITICAL(&stop_lock);
    stop_state.active = data[3] == 1;
    stop_state.asserted |= stop_state.active;
    portEXIT_CRITICAL(&stop_lock);
}

esp_err_t esp_now_stop_init(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK) return err;

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    config.nvs_enable = 0;
    err = esp_wifi_init(&config);
    if (err != ESP_OK) return err;
    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) return err;
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) return err;
    err = esp_wifi_start();
    if (err != ESP_OK) return err;
    err = esp_wifi_set_channel(ESP_NOW_STOP_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) return err;

    err = esp_now_init();
    if (err != ESP_OK) return err;
    return esp_now_register_recv_cb(receive_stop);
}

esp_now_stop_state_t esp_now_stop_poll(void)
{
    portENTER_CRITICAL(&stop_lock);
    esp_now_stop_state_t result = stop_state;
    stop_state.asserted = false;
    portEXIT_CRITICAL(&stop_lock);
    return result;
}
