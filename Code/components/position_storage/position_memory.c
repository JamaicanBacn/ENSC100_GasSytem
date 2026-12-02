#include "position_memory.h"
#include <stdint.h>
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "position.h"

#define NVS_STOP_BIT 0x100u

static const char *TAG = "position_memory";

static nvs_handle_t memory_handle;
static bool memory_ready;
static bool have_record;
static uint32_t last_record;

esp_err_t position_memory_init(int *position, bool *stopped, bool *saved)
{
    *saved = false;
    *position = 0;
    *stopped = false;
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) return err; // Do not erase unrelated NVS data.
    err = nvs_open("servo_state", NVS_READWRITE, &memory_handle);
    if (err != ESP_OK) return err;
    memory_ready = true;
    uint32_t record = 0;
    err = nvs_get_u32(memory_handle, "command", &record);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    if (record > ENCODER_DETENTS_PER_REV && record != NVS_STOP_BIT) {
        return ESP_ERR_INVALID_STATE;
    }
    *saved = true;
    have_record = true;
    last_record = record;
    *stopped = record == NVS_STOP_BIT;
    *position = *stopped ? 0 : (int)record;
    return ESP_OK;
}

// Store stop and position together as one NVS key. Only write changed values.
bool position_memory_save(int position, bool stopped)
{
    if (!memory_ready) return false;
    uint32_t record = stopped ? NVS_STOP_BIT : (uint32_t)position;
    if (have_record && record == last_record) return true;
    esp_err_t err = nvs_set_u32(memory_handle, "command", record);
    if (err == ESP_OK) err = nvs_commit(memory_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS save failed: %s", esp_err_to_name(err));
        return false;
    }
    have_record = true;
    last_record = record;
    ESP_LOGI(TAG, "Saved command: detents=%d stop=%d", position, stopped);
    return true;
}
