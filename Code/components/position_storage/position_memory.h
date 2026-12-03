#pragma once

#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    int position;
    bool local_stop;
    bool remote_stop;
    bool has_record;
} position_record_t;

esp_err_t position_memory_init(position_record_t *saved);
bool position_memory_save(int position, bool local_stop, bool remote_stop);
