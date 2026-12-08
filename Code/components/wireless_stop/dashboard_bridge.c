#include "dashboard_bridge.h"
#include "detector_control.h"
#include "device_presence.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "esp_mac.h"
#include "esp_now.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "network_peers.h"

typedef enum {
    SENSOR_BOARD, SENSOR_CHANNEL, MOTOR_OUTPUT, VALVE_ROUTE, ROUTING_SENSOR, DETECTOR_MODE
} report_kind_t;

typedef struct {
    uint8_t mac[6];
    report_kind_t kind;
    union {
        sensor_telemetry_t board;
        routed_sensor_report_t channel;
        motor_report_t motor;
        valve_route_t route;
        stop_route_t channel_id;
        detector_control_t detector;
    } report;
} dashboard_message_t;

typedef struct {
    bool assigned;
    TickType_t updated;
    motor_report_t report;
    bool has_route;
    valve_route_t route;
} motor_output_t;

static QueueHandle_t messages;
static QueueHandle_t valve_events;
static const uint8_t broadcast_mac[6] = {255, 255, 255, 255, 255, 255};
static uint8_t local_mac[6];
static const uint8_t routing_hub[6] = ROUTING_HUB_MAC;
static bool publish_wirelessly;
static motor_output_t outputs[16];
static device_presence_t devices[32];
static portMUX_TYPE output_lock = portMUX_INITIALIZER_UNLOCKED;

static int serial_reading(uint16_t adc)
{
    return adc == SENSOR_ADC_UNAVAILABLE ? -1 : adc;
}

static uint32_t presence_clock(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void note_device(char kind, const uint8_t mac[6])
{
    if (valve_has_mac(mac)) {
        device_presence_observe(devices, sizeof(devices) / sizeof(devices[0]), kind, mac, presence_clock());
    }
}

static void report_devices(void)
{
    const uint32_t now = presence_clock();
    for (unsigned i = 0; i < sizeof(devices) / sizeof(devices[0]); ++i) {
        device_presence_t *device = &devices[i];
        if (!device->kind) continue;
        device_presence_expire(device, now);
        printf("GAS_DEVICE %c " MACSTR " %u\n", device->kind, MAC2STR(device->mac),
               (unsigned)device->online);
    }
}

static void print_motor(const uint8_t mac[6], motor_report_t report)
{
    note_device('M', mac);
    printf("GAS_MOTOR " MACSTR " %u %u %u %u\n", MAC2STR(mac), (unsigned)report.output,
           (unsigned)report.flags, (unsigned)report.pulse_us, (unsigned)report.state);
}

static void print_route(valve_route_t route)
{
    printf("GAS_ROUTE " MACSTR " %u " MACSTR " %u %u %" PRIu32 "\n",
           MAC2STR(route.motor), (unsigned)route.output, MAC2STR(route.sensor.mac),
           (unsigned)route.sensor.channel, (unsigned)route.result, route.request);
}

static void print_message(const dashboard_message_t *message)
{
    switch (message->kind) {
    case SENSOR_BOARD: {
        note_device('S', message->mac);
        sensor_telemetry_t report = message->report.board;
        printf("GAS_SENSOR " MACSTR " %u %u %d %d\n", MAC2STR(message->mac),
               (unsigned)report.phase, (unsigned)report.alarm_channels,
               serial_reading(report.mq2_adc), serial_reading(report.mq5_adc));
        break;
    }
    case SENSOR_CHANNEL: {
        note_device('S', message->mac);
        routed_sensor_report_t report = message->report.channel;
        printf("GAS_CHANNEL " MACSTR " %u %u %d " MACSTR " %u %u\n", MAC2STR(message->mac),
               (unsigned)report.route, (unsigned)report.phase, serial_reading(report.adc),
               MAC2STR(report.servo_mac), (unsigned)report.output, (unsigned)report.servo_state);
        break;
    }
    case MOTOR_OUTPUT:
        print_motor(message->mac, message->report.motor);
        break;
    case VALVE_ROUTE:
        print_route(message->report.route);
        break;
    case ROUTING_SENSOR:
        note_device('S', message->mac);
        printf("GAS_ROUTE_SENSOR " MACSTR " %u\n", MAC2STR(message->mac),
               (unsigned)message->report.channel_id);
        break;
    case DETECTOR_MODE: {
        note_device('S', message->mac);
        detector_control_t report = message->report.detector;
        printf("GAS_DETECTOR " MACSTR " %u %u %" PRIu32 "\n", MAC2STR(message->mac),
               (unsigned)report.enabled, (unsigned)report.alarm_channels, report.request);
        break;
    }
    }
}

void dashboard_bridge_receive(const uint8_t sender[6], const uint8_t *data, size_t size)
{
    dashboard_message_t message;
    valve_event_t event = {0};
    if (routed_sensor_decode(data, size, &message.report.channel)) {
        message.kind = SENSOR_CHANNEL;
    } else if (sensor_telemetry_decode(data, size, &message.report.board)) {
        message.kind = SENSOR_BOARD;
    } else if (motor_report_decode(data, size, &message.report.motor)) {
        message.kind = MOTOR_OUTPUT;
    } else if (valve_route_decode(data, size, true, &message.report.route) &&
               !memcmp(sender, message.report.route.motor, 6)) {
        message.kind = VALVE_ROUTE;
    } else if (detector_control_decode(data, size, true, &message.report.detector) &&
               !memcmp(sender, message.report.detector.mac, 6)) {
        message.kind = DETECTOR_MODE;
    } else if (valve_alarm_decode(data, size, &event.data.alarm)) {
        memcpy(event.sender, sender, sizeof(event.sender));
        if (valve_events) xQueueSend(valve_events, &event, 0);
        if (event.data.alarm.route == STOP_ROUTE_LEGACY) return;
        message.kind = ROUTING_SENSOR;
        message.report.channel_id = event.data.alarm.route;
    } else {
        if (!valve_events) return;
        if (valve_route_decode(data, size, false, &event.data.route) &&
                   !memcmp(sender, routing_hub, 6) && !memcmp(local_mac, event.data.route.motor, 6)) {
            event.assignment = true;
        } else {
            return;
        }
        memcpy(event.sender, sender, sizeof(event.sender));
        xQueueSend(valve_events, &event, 0);
        return;
    }
    memcpy(message.mac, sender, sizeof(message.mac));
    xQueueSend(messages, &message, 0);
}

static bool broadcast_enabled(void)
{
    portENTER_CRITICAL(&output_lock);
    bool enabled = publish_wirelessly;
    portEXIT_CRITICAL(&output_lock);
    return enabled;
}

static void send_route(valve_route_t route)
{
    print_route(route);
    fflush(stdout);
    if (broadcast_enabled()) {
        uint8_t bytes[VALVE_ROUTE_SIZE];
        valve_route_encode(route, true, bytes);
        esp_now_send(broadcast_mac, bytes, sizeof(bytes));
    }
}

void dashboard_bridge_report_route(valve_route_t route)
{
    if (!route.request || route.result == VALVE_ROUTE_APPLIED) {
        valve_route_t current = route;
        current.request = 0;
        current.result = VALVE_ROUTE_CURRENT;
        portENTER_CRITICAL(&output_lock);
        outputs[route.output].has_route = true;
        outputs[route.output].route = current;
        portEXIT_CRITICAL(&output_lock);
    }
    if (route.request) send_route(route);
}

bool dashboard_bridge_next_valve_event(valve_event_t *event)
{
    return valve_events && xQueueReceive(valve_events, event, 0) == pdTRUE;
}

static bool parse_mac(const char *hex, uint8_t mac[6])
{
    if (strlen(hex) != 12) return false;
    for (unsigned i = 0; i < 6; ++i) {
        if (sscanf(hex + 2 * i, "%2hhx", &mac[i]) != 1) return false;
    }
    return true;
}

static void forward_assignment(const char *line)
{
    char motor[13], sensor[13];
    unsigned output, channel;
    int used = 0;
    valve_route_t route = {0};
    if (sscanf(line, "ASSIGN %12[0-9a-fA-F] %2u %12[0-9a-fA-F] %1u %10" SCNu32 "%n",
               motor, &output, sensor, &channel, &route.request, &used) != 5 || line[used] ||
        output >= 16 || channel >= STOP_ROUTE_COUNT || !route.request ||
        !parse_mac(motor, route.motor) || !parse_mac(sensor, route.sensor.mac)) return;
    route.output = output;
    route.sensor.channel = channel;
    if (!valve_has_mac(route.motor) || !valve_sensor_valid(route.sensor, false)) return;
    if (valve_events && !memcmp(route.motor, local_mac, 6)) {
        valve_event_t event = {.assignment = true, .data.route = route};
        xQueueSend(valve_events, &event, 0);
    } else if (broadcast_enabled()) {
        uint8_t bytes[VALVE_ROUTE_SIZE];
        valve_route_encode(route, false, bytes);
        esp_now_send(broadcast_mac, bytes, sizeof(bytes));
    }
}

static void forward_detector_command(const char *line)
{
    char target[13];
    unsigned enabled;
    int used = 0;
    detector_control_t command = {0};
    if (sscanf(line, "DETECTOR %12[0-9a-fA-F] %1u %10" SCNu32 "%n",
               target, &enabled, &command.request, &used) != 3 || line[used] ||
        enabled > 1 || !command.request || !parse_mac(target, command.mac) ||
        !valve_has_mac(command.mac) || memcmp(local_mac, routing_hub, 6) ||
        !broadcast_enabled()) return;
    command.enabled = enabled;
    uint8_t bytes[DETECTOR_CONTROL_SIZE];
    detector_control_encode(command, false, bytes);
    esp_now_send(broadcast_mac, bytes, sizeof(bytes));
}

static void read_commands(void)
{
    static char line[80];
    static size_t used;
    static bool overflow;
    char bytes[80];
    // The default ESP-IDF console UART read returns the bytes already in its FIFO.
    ssize_t count = read(STDIN_FILENO, bytes, sizeof(bytes));
    for (ssize_t i = 0; i < count; ++i) {
        if (bytes[i] == '\n' || bytes[i] == '\r') {
            if (!overflow && used) {
                line[used] = '\0';
                if (!strncmp(line, "DETECTOR ", 9)) forward_detector_command(line);
                else forward_assignment(line);
            }
            used = 0;
            overflow = false;
        } else if (used < sizeof(line) - 1) {
            line[used++] = bytes[i];
        } else {
            overflow = true;
        }
    }
}

static void report_local_motors(TickType_t now)
{
    for (unsigned output = 0; output < 16; ++output) {
        portENTER_CRITICAL(&output_lock);
        motor_output_t sample = outputs[output];
        bool broadcast = publish_wirelessly;
        portEXIT_CRITICAL(&output_lock);
        if (sample.has_route) send_route(sample.route);
        if (!sample.assigned) continue;
        if (now - sample.updated >= pdMS_TO_TICKS(STOP_LINK_TIMEOUT_MS)) {
            sample.report.flags = 0;
            sample.report.pulse_us = 0;
            sample.report.state = MOTOR_STATE_DRIVER_UNAVAILABLE;
        }
        print_motor(local_mac, sample.report);
        if (broadcast) {
            uint8_t packet[MOTOR_TELEMETRY_SIZE];
            motor_report_encode(sample.report, packet);
            esp_now_send(broadcast_mac, packet, sizeof(packet));
        }
    }
}

static void bridge_task(void *arg)
{
    (void)arg;
    TickType_t last_heartbeat = xTaskGetTickCount() - pdMS_TO_TICKS(STOP_HEARTBEAT_MS);
    for (;;) {
        read_commands();
        TickType_t now = xTaskGetTickCount();
        if (now - last_heartbeat >= pdMS_TO_TICKS(STOP_HEARTBEAT_MS)) {
            puts("GAS_HUB 1");
            report_local_motors(now);
            report_devices();
            fflush(stdout);
            last_heartbeat = now;
        }
        dashboard_message_t message;
        if (xQueueReceive(messages, &message, pdMS_TO_TICKS(30)) == pdTRUE) {
            print_message(&message);
            fflush(stdout);
        }
    }
}

esp_err_t dashboard_bridge_start(const uint8_t motor_mac[6])
{
    if (motor_mac) memcpy(local_mac, motor_mac, sizeof(local_mac));
    else {
        esp_err_t err = esp_read_mac(local_mac, ESP_MAC_WIFI_STA);
        if (err != ESP_OK) return err;
    }
    messages = xQueueCreate(32, sizeof(dashboard_message_t));
    if (!messages) return ESP_ERR_NO_MEM;
    if (motor_mac) {
        valve_events = xQueueCreate(32, sizeof(valve_event_t));
        if (!valve_events) {
            vQueueDelete(messages);
            messages = NULL;
            return ESP_ERR_NO_MEM;
        }
    }
    if (xTaskCreate(bridge_task, "dashboard", 4096, NULL, 1, NULL) != pdPASS) {
        if (valve_events) vQueueDelete(valve_events);
        valve_events = NULL;
        vQueueDelete(messages);
        messages = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t dashboard_bridge_enable_motor_broadcast(void)
{
    esp_now_peer_info_t peer = {.channel = STOP_LINK_CHANNEL, .ifidx = WIFI_IF_STA};
    memcpy(peer.peer_addr, broadcast_mac, sizeof(peer.peer_addr));
    esp_err_t result = esp_now_add_peer(&peer);
    if (result == ESP_OK || result == ESP_ERR_ESPNOW_EXIST) {
        portENTER_CRITICAL(&output_lock);
        publish_wirelessly = true;
        portEXIT_CRITICAL(&output_lock);
        return ESP_OK;
    }
    return result;
}

void dashboard_bridge_update_motor(motor_report_t report)
{
    if (report.output >= 16) return;
    TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&output_lock);
    outputs[report.output].assigned = true;
    outputs[report.output].updated = now;
    outputs[report.output].report = report;
    portEXIT_CRITICAL(&output_lock);
}
