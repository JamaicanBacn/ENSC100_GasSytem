#include "gas_alarm.h"

static void start_alarm(gas_alarm_t *alarm, gas_latch_t latch)
{
    ++alarm->event;
    if (alarm->event == 0) alarm->event = 1;
    alarm->latch = latch;
    alarm->alarm_channels = 0;
    alarm->acknowledged = false;
    alarm->tracking_clear = false;
    alarm->can_reset = false;
}

void gas_alarm_init(gas_alarm_t *alarm, uint32_t now)
{
    *alarm = (gas_alarm_t){.powered_at = now};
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
    alarm->mq2_adc = mq2;
    alarm->mq5_adc = mq5;
    uint8_t tripped = (mq2 >= GAS_TRIP_ADC ? SENSOR_MQ2 : 0) |
                      (mq5 >= GAS_TRIP_ADC ? SENSOR_MQ5 : 0);
    if (tripped) {
        if (alarm->latch != GAS_LATCH_REAL) start_alarm(alarm, GAS_LATCH_REAL);
        if (alarm->acknowledged &&
            ((alarm->can_reset && !sample_gap) || (tripped & ~alarm->alarm_channels) ||
             now - alarm->acknowledged_at >= GAS_ACK_SILENCE_MS)) {
            alarm->acknowledged = false;
        }
        alarm->alarm_channels |= tripped;
    }
    if (alarm->latch != GAS_LATCH_REAL) return;

    if (mq2 > GAS_CLEAR_ADC || mq5 > GAS_CLEAR_ADC) {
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
            alarm->acknowledged_at = now;
        } else if (alarm->can_reset) {
            alarm->latch = GAS_LATCH_NONE;
            alarm->alarm_channels = 0;
            alarm->acknowledged = false;
            alarm->tracking_clear = false;
            alarm->can_reset = false;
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
