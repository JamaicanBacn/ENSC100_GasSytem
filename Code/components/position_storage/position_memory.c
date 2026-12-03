#include "position_memory.h"
#include <stdint.h>
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "position.h"

#define NVS_LOCAL_STOP_BIT 0x100u
#define NVS_REMOTE_STOP_BIT 0x200u
#define NVS_STOP_BITS (NVS_LOCAL_STOP_BIT | NVS_REMOTE_STOP_BIT)

static const char *TAG = "position_memory";

static nvs_handle_t memory_handle;
static bool memory_ready;
static bool have_record;
static uint32_t last_record;

esp_err_t position_memory_init(position_record_t *saved)
{
    *saved = (position_record_t){0};
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) return err; // Do not erase unrelated NVS data.
    err = nvs_open("servo_state", NVS_READWRITE, &memory_handle);
    if (err != ESP_OK) return err;
    memory_ready = true;
    uint32_t record = 0;
    err = nvs_get_u32(memory_handle, "command", &record);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    uint32_t position = record & ~NVS_STOP_BITS;
    if (position > ENCODER_DETENTS_PER_REV || (position != 0 && (record & NVS_STOP_BITS))) {
        return ESP_ERR_INVALID_STATE;
    }
    saved->has_record = true;
    have_record = true;
    last_record = record;
    saved->position = (int)position;
    saved->local_stop = (record & NVS_LOCAL_STOP_BIT) != 0;
    saved->remote_stop = (record & NVS_REMOTE_STOP_BIT) != 0;
    return ESP_OK;
}

// Store stop and position together as one NVS key. Only write changed values.
bool position_memory_save(int position, bool local_stop, bool remote_stop)
{
    if (!memory_ready) return false;
    uint32_t stop_bits = (local_stop ? NVS_LOCAL_STOP_BIT : 0) |
                         (remote_stop ? NVS_REMOTE_STOP_BIT : 0);
    uint32_t record = stop_bits ? stop_bits : (uint32_t)position;
    if (have_record && record == last_record) return true;
    esp_err_t err = nvs_set_u32(memory_handle, "command", record);
    if (err == ESP_OK) err = nvs_commit(memory_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS save failed: %s", esp_err_to_name(err));
        return false;
    }
    have_record = true;
    last_record = record;
    ESP_LOGI(TAG, "Saved command: detents=%d local_stop=%d remote_stop=%d",
             position, local_stop, remote_stop);
    return true;
}
