#pragma once

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int esp_err_t;
enum {
    ESP_OK,
    ESP_ERR_INVALID_ARG,
    ESP_ERR_INVALID_STATE,
    ESP_ERR_NO_MEM,
    ESP_ERR_NVS_NOT_FOUND,
    ESP_ERR_ESPNOW_EXIST,
};
#define ESP_IDF_VERSION_MAJOR 6
#define ESP_IDF_VERSION_VAL(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(ESP_IDF_VERSION_MAJOR, 1, 0)
#define ESP_ERROR_CHECK(expr) assert((expr) == ESP_OK)
#define MACSTR "%02x:%02x:%02x:%02x:%02x:%02x"
#define MAC2STR(m) (m)[0], (m)[1], (m)[2], (m)[3], (m)[4], (m)[5]
void sim_log(const char *tag, const char *format, ...) __attribute__((format(__printf__, 2, 3)));
#define ESP_LOGI sim_log
#define ESP_LOGE sim_log
const char *esp_err_to_name(esp_err_t err);

enum {
    ESP_MAC_WIFI_STA,
    WIFI_STORAGE_RAM,
    WIFI_MODE_STA,
    WIFI_PS_NONE,
    WIFI_SECOND_CHAN_NONE,
    WIFI_IF_STA,
};
typedef struct { bool nvs_enable; } wifi_init_config_t;
#define WIFI_INIT_CONFIG_DEFAULT() ((wifi_init_config_t){.nvs_enable = true})
typedef struct {
    uint8_t peer_addr[6];
    int channel;
    int ifidx;
} esp_now_peer_info_t;
typedef struct { const uint8_t *src_addr; } esp_now_recv_info_t;
typedef void (*esp_now_recv_cb_t)(const esp_now_recv_info_t *, const uint8_t *, int);
esp_err_t esp_read_mac(uint8_t *mac, int type);
esp_err_t esp_netif_init(void);
esp_err_t esp_event_loop_create_default(void);
esp_err_t esp_wifi_init(const wifi_init_config_t *config);
esp_err_t esp_wifi_set_storage(int storage);
esp_err_t esp_wifi_set_mode(int mode);
esp_err_t esp_wifi_start(void);
esp_err_t esp_wifi_set_ps(int mode);
esp_err_t esp_wifi_set_channel(int primary, int secondary);
esp_err_t esp_now_init(void);
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *peer);
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb);
esp_err_t esp_now_send(const uint8_t *address, const uint8_t *data, size_t len);

typedef uint32_t TickType_t;
#define configTICK_RATE_HZ 100
#define portTICK_PERIOD_MS (1000 / configTICK_RATE_HZ)
#define pdMS_TO_TICKS(ms) ((ms) / portTICK_PERIOD_MS)
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS pdTRUE
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(lock) ((void)(lock))
#define portEXIT_CRITICAL(lock) ((void)(lock))
typedef struct sim_queue *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned capacity, size_t size);
int xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait);
int xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait);
void vQueueDelete(QueueHandle_t queue);
int xTaskCreate(void (*entry)(void *), const char *name, unsigned stack_size,
                void *arg, unsigned priority, void *handle);
TickType_t xTaskGetTickCount(void);
void vTaskDelay(TickType_t ticks);
void vTaskPrioritySet(void *task, unsigned priority);
int64_t esp_timer_get_time(void);

enum {
    GPIO_NUM_2 = 2, GPIO_NUM_4 = 4, GPIO_NUM_16 = 16, GPIO_NUM_17 = 17, GPIO_NUM_27 = 27,
    GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2, GPIO_PULLUP_ENABLE = 1,
};
typedef struct {
    uint64_t pin_bit_mask;
    int mode;
    int pull_up_en;
} gpio_config_t;
esp_err_t gpio_config(const gpio_config_t *config);
esp_err_t gpio_set_level(int pin, int level);
int gpio_get_level(int pin);

enum { ADC_UNIT_1, ADC_BITWIDTH_12, ADC_ATTEN_DB_12, ADC_CHANNEL_6, ADC_CHANNEL_7 };
typedef struct { int unit_id; } adc_oneshot_unit_init_cfg_t;
typedef struct { int bitwidth, atten; } adc_oneshot_chan_cfg_t;
typedef int adc_oneshot_unit_handle_t;
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *config,
                              adc_oneshot_unit_handle_t *handle);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t handle, int channel,
                                     const adc_oneshot_chan_cfg_t *config);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t handle, int channel, int *value);

enum { NVS_READWRITE };
typedef int nvs_handle_t;
esp_err_t nvs_flash_init(void);
esp_err_t nvs_open(const char *name, int mode, nvs_handle_t *handle);
esp_err_t nvs_get_u32(nvs_handle_t handle, const char *key, uint32_t *value);
esp_err_t nvs_set_u32(nvs_handle_t handle, const char *key, uint32_t value);
esp_err_t nvs_commit(nvs_handle_t handle);
void nvs_close(nvs_handle_t handle);
