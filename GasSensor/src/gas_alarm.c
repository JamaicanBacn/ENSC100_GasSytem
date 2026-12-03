#include "gas_alarm.h"

// Bench ADC counts from the detector sketch, with lower clear thresholds
// to keep minor changes around a trip point from releasing the latch.
#define MQ2_TRIP 1000
#define MQ5_TRIP 400
#define MQ2_CLEAR 900
#define MQ5_CLEAR 350

static void start_alarm(gas_alarm_t *alarm, gas_latch_t latch)
{
    ++alarm->event;
    if (alarm->event == 0) alarm->event = 1;
    alarm->latch = latch;
    alarm->acknowledged = false;
    alarm->tracking_clear = false;
    alarm->can_reset = false;
}

void gas_alarm_init(gas_alarm_t *alarm, uint32_t now, gas_latch_t saved)
{
    *alarm = (gas_alarm_t){.powered_at = now};
    if (saved != GAS_LATCH_NONE) start_alarm(alarm, saved);
}

bool gas_alarm_can_sample(const gas_alarm_t *alarm, uint32_t now)
{
    return now - alarm->powered_at >= GAS_WARMUP_MS;
}

void gas_alarm_sample(gas_alarm_t *alarm, uint32_t now, int mq2, int mq5)
{
    if (!gas_alarm_can_sample(alarm, now) || alarm->fault) return;

    bool sample_gap = alarm->has_sample && now - alarm->last_sample > GAS_SAMPLE_GAP_MS;
    alarm->has_sample = true;
    alarm->last_sample = now;
    if (mq2 > MQ2_TRIP || mq5 > MQ5_TRIP) {
        if (alarm->latch != GAS_LATCH_REAL) start_alarm(alarm, GAS_LATCH_REAL);
    }
    if (alarm->latch != GAS_LATCH_REAL) return;

    if (mq2 >= MQ2_CLEAR || mq5 >= MQ5_CLEAR) {
        alarm->tracking_clear = false;
        alarm->can_reset = false;
        return;
    }
    if (!alarm->tracking_clear || sample_gap) {
        alarm->tracking_clear = true;
        alarm->clear_since = now;
    }
    alarm->can_reset = now - alarm->clear_since >= GAS_CLEAR_MS;
}

void gas_alarm_press(gas_alarm_t *alarm, bool local_press, uint32_t now)
{
    if (alarm->fault) return;

    if (alarm->can_reset && now - alarm->last_sample > GAS_SAMPLE_GAP_MS) {
        alarm->can_reset = false;
        alarm->tracking_clear = false;
    }

    switch (alarm->latch) {
    case GAS_LATCH_REAL:
        if (!alarm->acknowledged) {
            alarm->acknowledged = true;
        } else if (alarm->can_reset) {
            alarm->latch = GAS_LATCH_NONE;
        }
        break;
    case GAS_LATCH_TEST:
        alarm->latch = GAS_LATCH_NONE;
        break;
    case GAS_LATCH_NONE:
        if (local_press && alarm->has_sample) start_alarm(alarm, GAS_LATCH_TEST);
        break;
    }
}

stop_phase_t gas_alarm_phase(const gas_alarm_t *alarm)
{
    if (alarm->fault) return STOP_FAULT;
    if (alarm->latch == GAS_LATCH_TEST) return STOP_TEST;
    if (alarm->latch != GAS_LATCH_REAL) return alarm->has_sample ? STOP_READY : STOP_WARMING;
    if (!alarm->acknowledged) return STOP_GAS;
    return alarm->can_reset ? STOP_RESET_READY : STOP_ACKNOWLEDGED;
}
