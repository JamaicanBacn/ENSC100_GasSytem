#include "esp_now_stop.h"
#include <string.h>
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define RECEIVER_DEPTH 8

static const char *TAG = "esp_now_stop";
static uint8_t peer_address[6];
static QueueHandle_t incoming;
static bool peer_registered;

#if ESP_IDF_VERSION_MAJOR >= 5
static void receive_stop(const esp_now_recv_info_t *info, const uint8_t *data, int length)
{
    const uint8_t *sender = info ? info->src_addr : NULL;
#else
static void receive_stop(const uint8_t *sender, const uint8_t *data, int length)
{
#endif
    stop_message_t message;
    if (sender && memcmp(sender, peer_address, sizeof(peer_address)) == 0 &&
        stop_decode(data, (size_t)length, &message)) {
        // The Wi-Fi task only decodes and queues. The controller owns its state.
        xQueueSend(incoming, &message, 0);
    }
}

esp_err_t esp_now_stop_init(const uint8_t peer_mac[6])
{
    uint8_t station[6];
    esp_err_t err = esp_read_mac(station, ESP_MAC_WIFI_STA);
    if (err != ESP_OK) return err;
    ESP_LOGI(TAG, "Station MAC: " MACSTR, MAC2STR(station));

    const uint8_t unset[6] = {0};
    if ((peer_mac[0] & 1) || memcmp(peer_mac, unset, sizeof(unset)) == 0 ||
        memcmp(peer_mac, station, sizeof(station)) == 0) {
        ESP_LOGE(TAG, "Invalid peer " MACSTR ". Check network_peers.local.h",
                 MAC2STR(peer_mac));
        return ESP_ERR_INVALID_ARG;
    }

    err = esp_netif_init();
    if (err != ESP_OK) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK) return err;

    wifi_init_config_t wifi = WIFI_INIT_CONFIG_DEFAULT();
    wifi.nvs_enable = 0;
    err = esp_wifi_init(&wifi);
    if (err != ESP_OK) return err;
    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) return err;
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) return err;
    err = esp_wifi_start();
    if (err != ESP_OK) return err;
    err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err != ESP_OK) return err;
    err = esp_wifi_set_channel(STOP_LINK_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) return err;

    err = esp_now_init();
    if (err != ESP_OK) return err;
    memcpy(peer_address, peer_mac, sizeof(peer_address));
    esp_now_peer_info_t peer = {.channel = STOP_LINK_CHANNEL, .ifidx = WIFI_IF_STA};
    memcpy(peer.peer_addr, peer_address, sizeof(peer.peer_addr));
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK) return err;

    incoming = xQueueCreate(RECEIVER_DEPTH, sizeof(stop_message_t));
    if (!incoming) return ESP_ERR_NO_MEM;
    err = esp_now_register_recv_cb(receive_stop);
    if (err == ESP_OK) {
        peer_registered = true;
        ESP_LOGI(TAG, "Peer " MACSTR " on channel %d", MAC2STR(peer_address), STOP_LINK_CHANNEL);
    }
    return err;
}

bool esp_now_stop_receive(stop_message_t *message)
{
    return peer_registered && xQueueReceive(incoming, message, 0) == pdTRUE;
}

esp_err_t esp_now_stop_send(stop_message_t message)
{
    if (!peer_registered) return ESP_ERR_INVALID_STATE;
    uint8_t packet[STOP_PACKET_SIZE];
    stop_encode(message, packet);
    return esp_now_send(peer_address, packet, sizeof(packet));
}
