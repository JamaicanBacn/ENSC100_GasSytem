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
static uint8_t peer_addresses[STOP_ROUTE_COUNT][6];
static QueueHandle_t incoming;
static bool peer_registered[STOP_ROUTE_COUNT];
static bool receiving;
static esp_now_telemetry_handler_t receive_telemetry;

#if ESP_IDF_VERSION_MAJOR >= 5
static void receive_stop(const esp_now_recv_info_t *info, const uint8_t *data, int length)
{
    const uint8_t *sender = info ? info->src_addr : NULL;
#else
static void receive_stop(const uint8_t *sender, const uint8_t *data, int length)
{
#endif
    if (!sender || !data || length <= 0) return;
    stop_message_t message;
    if (!stop_decode(data, (size_t)length, &message)) {
        if (receive_telemetry) receive_telemetry(sender, data, (size_t)length);
        return;
    }
    if (peer_registered[message.route] &&
        memcmp(sender, peer_addresses[message.route], sizeof(peer_addresses[0])) == 0) {
        // The Wi-Fi task only decodes and queues. The controller owns its state.
        xQueueSend(incoming, &message, 0);
    }
}

esp_err_t esp_now_stop_init(const uint8_t peers[STOP_ROUTE_COUNT][6],
                            esp_now_telemetry_handler_t telemetry_handler)
{
    uint8_t station[6];
    esp_err_t err = esp_read_mac(station, ESP_MAC_WIFI_STA);
    if (err != ESP_OK) return err;
    ESP_LOGI(TAG, "Station MAC: " MACSTR, MAC2STR(station));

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

    const uint8_t unset[6] = {0};
    bool has_peer = false;
    for (unsigned route = 0; peers && route < STOP_ROUTE_COUNT; ++route) {
        const uint8_t *mac = peers[route];
        if (memcmp(mac, unset, sizeof(unset)) == 0) continue;
        if ((mac[0] & 1) || memcmp(mac, station, sizeof(station)) == 0) {
            ESP_LOGE(TAG, "Invalid route %u peer " MACSTR, route, MAC2STR(mac));
            continue;
        }

        esp_now_peer_info_t peer = {.channel = STOP_LINK_CHANNEL, .ifidx = WIFI_IF_STA};
        memcpy(peer.peer_addr, mac, sizeof(peer.peer_addr));
        err = esp_now_add_peer(&peer);
        if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
            ESP_LOGE(TAG, "Route %u peer: %s", route, esp_err_to_name(err));
            continue;
        }
        memcpy(peer_addresses[route], mac, sizeof(peer_addresses[route]));
        peer_registered[route] = true;
        has_peer = true;
        ESP_LOGI(TAG, "Route %u peer " MACSTR " on channel %d", route, MAC2STR(mac),
                 STOP_LINK_CHANNEL);
    }
    if (!has_peer && !telemetry_handler) return ESP_OK;
    if (has_peer) {
        incoming = xQueueCreate(RECEIVER_DEPTH, sizeof(stop_message_t));
        if (!incoming) return ESP_ERR_NO_MEM;
    }
    receive_telemetry = telemetry_handler;
    err = esp_now_register_recv_cb(receive_stop);
    receiving = has_peer && err == ESP_OK;
    return err;
}

bool esp_now_stop_receive(stop_message_t *message)
{
    return receiving && xQueueReceive(incoming, message, 0) == pdTRUE;
}

esp_err_t esp_now_stop_send(stop_message_t message)
{
    if (!receiving || (unsigned)message.route >= STOP_ROUTE_COUNT ||
        !peer_registered[message.route]) return ESP_ERR_INVALID_STATE;
    uint8_t packet[STOP_PACKET_SIZE];
    stop_encode(message, packet);
    return esp_now_send(peer_addresses[message.route], packet, sizeof(packet));
}
