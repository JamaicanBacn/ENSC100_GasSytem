#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t position_memory_init(int *position, bool *stopped, bool *saved);
bool position_memory_save(int position, bool stopped);
