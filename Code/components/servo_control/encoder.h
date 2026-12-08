#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int position;
    int a;
    int b;
    uint32_t edges;
} encoder_sample_t;

void encoder_init(void);
void encoder_start_input_monitor(void);
void encoder_set_state(bool stopped, int position);
encoder_sample_t encoder_sample(void);
