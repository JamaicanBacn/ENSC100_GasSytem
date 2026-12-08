#pragma once

#include "sensor_telemetry.h"

#define GAS_WARMUP_MS 20000
#define GAS_CLEAR_MS 5000
#define GAS_SAMPLE_GAP_MS 2000
#define GAS_ACK_SILENCE_MS 30000
#define GAS_TRIP_ADC 1200
#define GAS_CLEAR_ADC 900

typedef enum {
    GAS_LATCH_NONE,
    GAS_LATCH_TEST,
    GAS_LATCH_REAL,
} gas_latch_t;

typedef struct {
    gas_latch_t latch;
    uint32_t event;
    uint32_t powered_at;
    uint32_t clear_since;
    uint32_t last_sample;
    uint32_t acknowledged_at;
    uint16_t mq2_adc;
    uint16_t mq5_adc;
    uint8_t alarm_channels;
    bool has_sample;
    bool acknowledged;
    bool tracking_clear;
    bool can_reset;
    bool fault;
} gas_alarm_t;

void gas_alarm_init(gas_alarm_t *alarm, uint32_t now);
bool gas_alarm_can_sample(const gas_alarm_t *alarm, uint32_t now);
void gas_alarm_sample(gas_alarm_t *alarm, uint32_t now, int mq2, int mq5);
void gas_alarm_press(gas_alarm_t *alarm, bool local_press, uint32_t now);
stop_phase_t gas_alarm_phase(const gas_alarm_t *alarm);
