#include "valve_route_memory.h"
#include <stdio.h>
#include "nvs.h"

esp_err_t valve_route_load(unsigned output, valve_sensor_t *sensor)
{
    if (output >= 16) return ESP_ERR_INVALID_ARG;
    char key[8];
    snprintf(key, sizeof(key), "valve%u", output);
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("valve_routes", NVS_READONLY, &nvs);
    if (err != ESP_OK) return err;
    uint8_t bytes[7];
    size_t size = sizeof(bytes);
    err = nvs_get_blob(nvs, key, bytes, &size);
    nvs_close(nvs);
    if (err == ESP_OK) {
        if (size != sizeof(bytes)) return ESP_ERR_INVALID_STATE;
        memcpy(sensor->mac, bytes, sizeof(sensor->mac));
        sensor->channel = bytes[6];
        if (!valve_sensor_valid(*sensor, false)) return ESP_ERR_INVALID_STATE;
    }
    return err;
}

esp_err_t valve_route_save(unsigned output, valve_sensor_t sensor)
{
    if (output >= 16) return ESP_ERR_INVALID_ARG;
    char key[8];
    snprintf(key, sizeof(key), "valve%u", output);
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("valve_routes", NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;
    uint8_t bytes[7];
    memcpy(bytes, sensor.mac, sizeof(sensor.mac));
    bytes[6] = sensor.channel;
    err = nvs_set_blob(nvs, key, bytes, sizeof(bytes));
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}
