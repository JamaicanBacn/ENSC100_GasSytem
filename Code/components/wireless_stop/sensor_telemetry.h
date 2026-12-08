#pragma once

#include "stop_protocol.h"

#define SENSOR_MQ2 1
#define SENSOR_MQ5 2
#define SENSOR_TELEMETRY_SIZE 10
#define SENSOR_ADC_UNAVAILABLE UINT16_MAX

typedef struct {
    stop_phase_t phase;
    uint8_t alarm_channels;
    uint16_t mq2_adc;
    uint16_t mq5_adc;
} sensor_telemetry_t;

static inline void sensor_telemetry_encode(sensor_telemetry_t report,
                                           uint8_t packet[SENSOR_TELEMETRY_SIZE])
{
    packet[0] = 'M';
    packet[1] = 'Q';
    packet[2] = 'T';
    packet[3] = 1;
    packet[4] = report.phase;
    packet[5] = report.alarm_channels;
    packet[6] = report.mq2_adc & 0xff;
    packet[7] = report.mq2_adc >> 8;
    packet[8] = report.mq5_adc & 0xff;
    packet[9] = report.mq5_adc >> 8;
}

static inline bool sensor_telemetry_decode(const uint8_t *packet, size_t size,
                                           sensor_telemetry_t *report)
{
    if (size != SENSOR_TELEMETRY_SIZE || packet[0] != 'M' || packet[1] != 'Q' ||
        packet[2] != 'T' || packet[3] != 1 || packet[4] > STOP_FAULT ||
        packet[5] > (SENSOR_MQ2 | SENSOR_MQ5)) return false;

    uint16_t mq2 = packet[6] | (packet[7] << 8);
    uint16_t mq5 = packet[8] | (packet[9] << 8);
    if ((mq2 > 4095 && mq2 != SENSOR_ADC_UNAVAILABLE) ||
        (mq5 > 4095 && mq5 != SENSOR_ADC_UNAVAILABLE)) return false;

    *report = (sensor_telemetry_t){packet[4], packet[5], mq2, mq5};
    return true;
}

#define ROUTED_SENSOR_TELEMETRY_SIZE 15

typedef enum {
    SENSOR_SERVO_UNASSIGNED,
    SENSOR_SERVO_PENDING,
    SENSOR_SERVO_APPLIED,
    SENSOR_SERVO_OFFLINE,
} sensor_servo_state_t;

typedef struct {
    stop_route_t route;
    stop_phase_t phase;
    uint16_t adc;
    uint8_t servo_mac[6];
    uint8_t output;
    sensor_servo_state_t servo_state;
} routed_sensor_report_t;

static inline void routed_sensor_encode(routed_sensor_report_t report,
                                        uint8_t packet[ROUTED_SENSOR_TELEMETRY_SIZE])
{
    packet[0] = 'M';
    packet[1] = 'Q';
    packet[2] = 'T';
    packet[3] = 2;
    packet[4] = report.route;
    packet[5] = report.phase;
    packet[6] = report.adc & 0xff;
    packet[7] = report.adc >> 8;
    for (unsigned i = 0; i < 6; ++i) packet[8 + i] = report.servo_mac[i];
    packet[14] = (report.servo_state << 4) | report.output;
}

static inline bool routed_sensor_decode(const uint8_t *packet, size_t size,
                                        routed_sensor_report_t *report)
{
    if (size != ROUTED_SENSOR_TELEMETRY_SIZE || packet[0] != 'M' || packet[1] != 'Q' ||
        packet[2] != 'T' || packet[3] != 2 || packet[4] < STOP_ROUTE_MQ2 ||
        packet[4] > STOP_ROUTE_MQ5 || packet[5] > STOP_FAULT ||
        (packet[14] >> 4) > SENSOR_SERVO_OFFLINE) return false;

    uint16_t adc = packet[6] | (packet[7] << 8);
    if (adc > 4095 && adc != SENSOR_ADC_UNAVAILABLE) return false;
    *report = (routed_sensor_report_t){
        .route = packet[4], .phase = packet[5], .adc = adc,
        .output = packet[14] & 0x0f, .servo_state = packet[14] >> 4,
    };
    for (unsigned i = 0; i < 6; ++i) report->servo_mac[i] = packet[8 + i];
    return true;
}

#define MOTOR_TELEMETRY_V1_SIZE 8
#define MOTOR_TELEMETRY_SIZE 9
#define MOTOR_DRIVER_READY 1
#define MOTOR_STOPPED 2
#define MOTOR_DETECTOR_ONLINE 4

typedef enum {
    MOTOR_STATE_UNSPECIFIED,
    MOTOR_STATE_DRIVER_UNAVAILABLE,
    MOTOR_STATE_READY,
    MOTOR_STATE_HOMING,
    MOTOR_STATE_SENSOR_STOP,
    MOTOR_STATE_LOCAL_STOP,
    MOTOR_STATE_WAITING_FOR_DETECTOR,
    MOTOR_STATE_MONITOR_ONLY,
    MOTOR_STATE_ROUTING_FAULT,
} motor_state_t;

typedef struct {
    uint8_t output;
    uint8_t flags;
    uint16_t pulse_us;
    motor_state_t state;
} motor_report_t;

static inline void motor_report_encode(motor_report_t report, uint8_t packet[MOTOR_TELEMETRY_SIZE])
{
    packet[0] = 'M';
    packet[1] = 'O';
    packet[2] = 'T';
    packet[3] = 2;
    packet[4] = report.output;
    packet[5] = report.flags;
    packet[6] = report.pulse_us & 0xff;
    packet[7] = report.pulse_us >> 8;
    packet[8] = report.state;
}

static inline bool motor_report_decode(const uint8_t *packet, size_t size, motor_report_t *report)
{
    if ((size != MOTOR_TELEMETRY_SIZE && size != MOTOR_TELEMETRY_V1_SIZE) ||
        packet[0] != 'M' || packet[1] != 'O' || packet[2] != 'T' || packet[4] >= 16 || packet[5] > 7 ||
        packet[3] != (size == MOTOR_TELEMETRY_SIZE ? 2 : 1)) return false;
    motor_state_t state = size == MOTOR_TELEMETRY_SIZE ? packet[8] : MOTOR_STATE_UNSPECIFIED;
    if (state > MOTOR_STATE_ROUTING_FAULT) return false;
    uint16_t pulse_us = packet[6] | (packet[7] << 8);
    if (pulse_us >= 20000 || (pulse_us != 0) != !!(packet[5] & MOTOR_DRIVER_READY)) return false;
    *report = (motor_report_t){.output = packet[4], .flags = packet[5], .pulse_us = pulse_us,
                               .state = state};
    return true;
}
