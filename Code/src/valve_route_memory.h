#pragma once

#include "esp_err.h"
#include "valve_routing.h"

esp_err_t valve_route_load(unsigned output, valve_sensor_t *sensor);
esp_err_t valve_route_save(unsigned output, valve_sensor_t sensor);
