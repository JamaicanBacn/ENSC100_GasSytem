#include "detector_control.h"
#include "detector_link.h"
#include "gas_alarm.h"
#include <inttypes.h>
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_now_stop.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "network_peers.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "stop_button.h"
#include "valve_routing.h"
#include <string.h>

#define MQ2_POWER GPIO_NUM_16
#define MQ5_POWER GPIO_NUM_17
#define MQ2_ADC ADC_CHANNEL_6 // GPIO34 on ADC1, which remains available with Wi-Fi.
#define MQ5_ADC ADC_CHANNEL_7 // GPIO35 on ADC1.
#define ALARM_LED GPIO_NUM_2
#define ALARM_BUZZER GPIO_NUM_4
#define SAMPLE_MS 50
#define SAMPLES_PER_AVERAGE 20

// ESP-IDF renamed the highest attenuation setting and later removed the alias.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 3)
#define MQ_ADC_ATTENUATION ADC_ATTEN_DB_12
#else
#define MQ_ADC_ATTENUATION ADC_ATTEN_DB_11
#endif

static const char *TAG = "gas_detector";
static adc_oneshot_unit_handle_t adc;
static const uint8_t telemetry_broadcast[6] = {255, 255, 255, 255, 255, 255};
static const uint8_t routing_hub[6] = ROUTING_HUB_MAC;
static uint8_t station[6];
static QueueHandle_t detector_commands;

typedef struct {
    uint32_t last_read;
    int sum;
    unsigned count;
} sample_window_t;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void receive_detector_command(const uint8_t sender[6], const uint8_t *data, size_t size)
{
    detector_control_t command;
    if (detector_commands && !memcmp(sender, routing_hub, sizeof(routing_hub)) &&
        detector_control_decode(data, size, false, &command) &&
        !memcmp(command.mac, station, sizeof(station))) {
        xQueueSend(detector_commands, &command, 0);
    }
}

static void set_detection_power(bool enabled, gas_alarm_t alarms[STOP_ROUTE_COUNT],
                                sample_window_t windows[STOP_ROUTE_COUNT], uint32_t now)
{
    gpio_set_level(MQ2_POWER, enabled);
    gpio_set_level(MQ5_POWER, enabled);
    for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
        gas_alarm_t *alarm = &alarms[route];
        alarm->powered_at = now;
        alarm->has_sample = false;
        alarm->tracking_clear = false;
        alarm->can_reset = false;
        windows[route] = (sample_window_t){.last_read = now};
    }
    ESP_LOGI(TAG, "%s", enabled ? "Detection enabled, warming up" : "Detection paused, heaters off");
}

static void send_detector_status(bool enabled, uint32_t request, uint8_t alarm_channels)
{
    detector_control_t status = {
        .enabled = enabled, .request = request, .alarm_channels = alarm_channels,
    };
    memcpy(status.mac, station, sizeof(status.mac));
    uint8_t packet[DETECTOR_CONTROL_SIZE];
    detector_control_encode(status, true, packet);
    esp_now_send(telemetry_broadcast, packet, sizeof(packet));
}

static esp_err_t start_session(uint32_t *session)
{
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) return err;
    nvs_handle_t memory;
    err = nvs_open("gas_alarm", NVS_READWRITE, &memory);
    if (err != ESP_OK) return err;

    uint32_t last_session = 0;
    err = nvs_get_u32(memory, "session", &last_session);
    if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) {
        uint32_t next = last_session + 1;
        if (!next) next = 1;
        err = nvs_set_u32(memory, "session", next);
        if (err == ESP_OK) err = nvs_commit(memory);
        if (err == ESP_OK) *session = next;
    }
    nvs_close(memory);
    return err;
}

static esp_err_t init_adc(void)
{
    const adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    esp_err_t err = adc_oneshot_new_unit(&unit, &adc);
    if (err != ESP_OK) return err;

    const adc_oneshot_chan_cfg_t channel = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = MQ_ADC_ATTENUATION,
    };
    err = adc_oneshot_config_channel(adc, MQ2_ADC, &channel);
    if (err != ESP_OK) return err;
    return adc_oneshot_config_channel(adc, MQ5_ADC, &channel);
}

static void sample_sensors(gas_alarm_t alarms[STOP_ROUTE_COUNT],
                           sample_window_t windows[STOP_ROUTE_COUNT], uint32_t now)
{
    int average[STOP_ROUTE_COUNT] = {0};
    bool averaged[STOP_ROUTE_COUNT] = {0};
    for (stop_route_t route = STOP_ROUTE_MQ2; route < STOP_ROUTE_COUNT; ++route) {
        gas_alarm_t *alarm = &alarms[route];
        sample_window_t *window = &windows[route];
        if (alarm->fault || !gas_alarm_can_sample(alarm, now) ||
            now - window->last_read < SAMPLE_MS) continue;

        int reading;
        if (adc_oneshot_read(adc, route == STOP_ROUTE_MQ2 ? MQ2_ADC : MQ5_ADC, &reading) != ESP_OK) {
            ESP_LOGE(TAG, "Sensor route %u ADC read failed", (unsigned)route);
            alarm->fault = true;
            alarms[STOP_ROUTE_LEGACY].fault = true;
            continue;
        }

        window->last_read = now;
        window->sum += reading;
        if (++window->count == SAMPLES_PER_AVERAGE) {
            average[route] = window->sum / SAMPLES_PER_AVERAGE;
            averaged[route] = true;
            gas_alarm_sample(alarm, now, route == STOP_ROUTE_MQ2 ? average[route] : 0,
                             route == STOP_ROUTE_MQ5 ? average[route] : 0);
            *window = (sample_window_t){.last_read = now};
        }
    }
    if (averaged[STOP_ROUTE_MQ2] && averaged[STOP_ROUTE_MQ5]) {
        gas_alarm_sample(&alarms[STOP_ROUTE_LEGACY], now, average[STOP_ROUTE_MQ2],
                         average[STOP_ROUTE_MQ5]);
        ESP_LOGI(TAG, "MQ-2=%d MQ-5=%d", average[STOP_ROUTE_MQ2], average[STOP_ROUTE_MQ5]);
    }
}

static bool update_snapshot(detector_link_t *link, const gas_alarm_t *alarm, bool enabled)
{
    stop_phase_t phase = !enabled ? STOP_FAULT :
                         !alarm->has_sample && !alarm->fault ? STOP_WARMING : gas_alarm_phase(alarm);
    if (detector_link_update(link, phase, alarm->event)) {
        ESP_LOGI(TAG, "Route %u state=%d event=%" PRIu32, (unsigned)link->snapshot.route,
                 phase, alarm->event);
        return true;
    }
    return false;
}

static void broadcast_alarm(stop_message_t snapshot)
{
    if (!snapshot.session) return;
    snapshot.kind = STOP_STATUS;
    uint8_t packet[VALVE_ALARM_SIZE] = {'A'};
    stop_encode(snapshot, packet + 1);
    esp_now_send(telemetry_broadcast, packet, sizeof(packet));
}

static void press_detector_button(gas_alarm_t alarms[STOP_ROUTE_COUNT], bool legacy,
                                  stop_route_t *test_route, uint32_t now)
{
    if (legacy) {
        gas_alarm_press(&alarms[STOP_ROUTE_LEGACY], true, now);
        return;
    }
    bool handled_alarm = false;
    for (stop_route_t route = STOP_ROUTE_MQ2; route < STOP_ROUTE_COUNT; ++route) {
        if (alarms[route].has_sample && stop_phase_has_button_action(gas_alarm_phase(&alarms[route]))) {
            gas_alarm_press(&alarms[route], false, now);
            handled_alarm = true;
        }
    }
    if (handled_alarm) return;

    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        stop_route_t route = *test_route;
        *test_route = route == STOP_ROUTE_MQ2 ? STOP_ROUTE_MQ5 : STOP_ROUTE_MQ2;
        if (gas_alarm_phase(&alarms[route]) == STOP_READY) {
            gas_alarm_press(&alarms[route], true, now);
            return;
        }
    }
}

static void update_alert(stop_phase_t first, stop_phase_t second, uint32_t now)
{
    bool blink = (now / 250) % 2 == 0;
    bool audible = first == STOP_TEST || first == STOP_GAS ||
                   second == STOP_TEST || second == STOP_GAS;
    bool led = first >= STOP_TEST || second >= STOP_TEST ||
               (blink && (first == STOP_WARMING || second == STOP_WARMING));
    gpio_set_level(ALARM_LED, led);
    gpio_set_level(ALARM_BUZZER, audible && blink);
}

static void send_telemetry(const gas_alarm_t *alarm, stop_phase_t phase)
{
    sensor_telemetry_t report = {
        .phase = phase,
        .alarm_channels = alarm->alarm_channels,
        .mq2_adc = alarm->has_sample ? alarm->mq2_adc : SENSOR_ADC_UNAVAILABLE,
        .mq5_adc = alarm->has_sample ? alarm->mq5_adc : SENSOR_ADC_UNAVAILABLE,
    };
    uint8_t packet[SENSOR_TELEMETRY_SIZE];
    sensor_telemetry_encode(report, packet);
    esp_now_send(telemetry_broadcast, packet, sizeof(packet));
}

static void send_routed_telemetry(const gas_alarm_t *alarm, const detector_link_t *link,
                                  const uint8_t peer[6], uint32_t now)
{
    stop_route_t route = link->snapshot.route;
    routed_sensor_report_t report = {
        .route = route,
        .phase = link->snapshot.phase,
        .adc = SENSOR_ADC_UNAVAILABLE,
        .output = network_routes[route].output,
        .servo_state = SENSOR_SERVO_UNASSIGNED,
    };
    if (alarm->has_sample) {
        report.adc = route == STOP_ROUTE_MQ2 ? alarm->mq2_adc : alarm->mq5_adc;
    }
    if (network_has_mac(peer)) {
        memcpy(report.servo_mac, peer, sizeof(report.servo_mac));
        if (detector_link_live(link, now)) {
            report.servo_state = link->applied_revision == link->snapshot.revision
                                 ? SENSOR_SERVO_APPLIED : SENSOR_SERVO_PENDING;
        } else {
            report.servo_state = now - alarm->powered_at < STOP_LINK_TIMEOUT_MS
                                 ? SENSOR_SERVO_PENDING : SENSOR_SERVO_OFFLINE;
        }
    }
    uint8_t packet[ROUTED_SENSOR_TELEMETRY_SIZE];
    routed_sensor_encode(report, packet);
    esp_now_send(telemetry_broadcast, packet, sizeof(packet));
}

void app_main(void)
{
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << MQ2_POWER) | (1ULL << MQ5_POWER) |
                        (1ULL << ALARM_LED) | (1ULL << ALARM_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_set_level(ALARM_BUZZER, 0));
    ESP_ERROR_CHECK(gpio_config(&outputs));
    gpio_set_level(ALARM_LED, 0);
    gpio_set_level(MQ2_POWER, 1);
    gpio_set_level(MQ5_POWER, 1);
    uint32_t powered_at = now_ms();
    ESP_LOGI(TAG, "Both heaters on, warming up for %d seconds", GAS_WARMUP_MS / 1000);
    ESP_LOGI(TAG, "Bench ADC settings: trip >= %d, clear <= %d", GAS_TRIP_ADC, GAS_CLEAR_ADC);
    stop_button_init();

    uint32_t session = 0;
    esp_err_t session_err = start_session(&session);
    if (session_err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW session counter unavailable: %s", esp_err_to_name(session_err));
    }
    esp_err_t adc_err = init_adc();
    if (adc_err != ESP_OK) {
        ESP_LOGE(TAG, "Detector ADC initialization failed: %s", esp_err_to_name(adc_err));
    }
    detector_link_t links[STOP_ROUTE_COUNT] = {0};
    gas_alarm_t alarms[STOP_ROUTE_COUNT];
    for (stop_route_t route = STOP_ROUTE_LEGACY; route < STOP_ROUTE_COUNT; ++route) {
        gas_alarm_init(&alarms[route], powered_at);
        alarms[route].fault = adc_err != ESP_OK;
        links[route].snapshot.session = session;
        links[route].snapshot.route = route;
    }

    uint8_t peers[STOP_ROUTE_COUNT][6] = {0};
    ESP_ERROR_CHECK(esp_read_mac(station, ESP_MAC_WIFI_STA));
    if (network_has_mac(routing_hub)) {
        detector_commands = xQueueCreate(4, sizeof(detector_control_t));
        if (!detector_commands) ESP_LOGE(TAG, "Could not enable dashboard detector control");
    }
    bool legacy = !network_has_sensor_routes() && network_has_mac(network_routes[STOP_ROUTE_LEGACY].servo);
    if (legacy) {
        memcpy(peers[STOP_ROUTE_LEGACY], network_routes[STOP_ROUTE_LEGACY].servo,
               sizeof(peers[0]));
    } else {
        for (stop_route_t route = STOP_ROUTE_MQ2; route < STOP_ROUTE_COUNT; ++route) {
            if (memcmp(network_routes[route].detector, station, sizeof(station)) == 0) {
                memcpy(peers[route], network_routes[route].servo, sizeof(peers[route]));
            }
        }
    }
    esp_err_t radio_err = esp_now_stop_init(peers, receive_detector_command);
    if (radio_err != ESP_OK) ESP_LOGE(TAG, "ESP-NOW: %s", esp_err_to_name(radio_err));
    bool telemetry_enabled = false;
    if (radio_err == ESP_OK) {
        esp_now_peer_info_t broadcast = {.channel = STOP_LINK_CHANNEL, .ifidx = WIFI_IF_STA};
        memcpy(broadcast.peer_addr, telemetry_broadcast, sizeof(telemetry_broadcast));
        esp_err_t telemetry_err = esp_now_add_peer(&broadcast);
        telemetry_enabled = telemetry_err == ESP_OK;
        if (telemetry_err != ESP_OK) {
            ESP_LOGE(TAG, "Dashboard broadcast: %s", esp_err_to_name(telemetry_err));
        }
    }
    sample_window_t windows[STOP_ROUTE_COUNT] = {0};
    bool online[STOP_ROUTE_COUNT] = {0};
    stop_route_t test_route = STOP_ROUTE_MQ2;
    const stop_route_t first = legacy ? STOP_ROUTE_LEGACY : STOP_ROUTE_MQ2;
    const stop_route_t end = legacy ? STOP_ROUTE_MQ2 : STOP_ROUTE_COUNT;
    uint32_t last_telemetry = powered_at - STOP_HEARTBEAT_MS;
    bool enabled = true;
    const TickType_t period = (10 * configTICK_RATE_HZ + 999) / 1000;
    for (;;) {
        uint32_t now = now_ms();
        detector_control_t command = {0};
        if (detector_commands && telemetry_enabled &&
            xQueueReceive(detector_commands, &command, 0) == pdTRUE && command.enabled != enabled) {
            enabled = command.enabled;
            set_detection_power(enabled, alarms, windows, now);
        }
        if (enabled) sample_sensors(alarms, windows, now);
        if (stop_button_pressed_event() && enabled && (!legacy || alarms[first].has_sample)) {
            press_detector_button(alarms, legacy, &test_route, now);
        }
        for (stop_route_t route = first; route < end; ++route) {
            if (update_snapshot(&links[route], &alarms[route], enabled) && telemetry_enabled) {
                broadcast_alarm(links[route].snapshot);
            }
        }

        stop_message_t incoming;
        while (esp_now_stop_receive(&incoming)) {
            stop_route_t route = incoming.route;
            if (detector_link_receive(&links[route], incoming, now)) {
                gas_alarm_press(&alarms[route], false, now);
                if (update_snapshot(&links[route], &alarms[route], enabled) && telemetry_enabled) {
                    broadcast_alarm(links[route].snapshot);
                }
            }
        }
        for (stop_route_t route = first; route < end; ++route) {
            detector_link_t *link = &links[route];
            bool live = detector_link_live(link, now);
            if (online[route] != live) {
                online[route] = live;
                ESP_LOGI(TAG, "%s (route %u)", live ? "Servo link up" : "Servo link lost",
                         (unsigned)route);
            }
            stop_message_t outgoing;
            if (radio_err == ESP_OK && network_has_mac(peers[route]) &&
                detector_link_next(link, now, &outgoing)) {
                esp_now_stop_send(outgoing);
            }
        }

        if (telemetry_enabled && (command.request || now - last_telemetry >= STOP_HEARTBEAT_MS)) {
            last_telemetry = now;
            for (stop_route_t route = first; route < end; ++route) {
                broadcast_alarm(links[route].snapshot);
            }
            if (legacy) {
                send_telemetry(&alarms[first], links[first].snapshot.phase);
            } else {
                for (stop_route_t route = first; route < end; ++route) {
                    send_routed_telemetry(&alarms[route], &links[route], peers[route], now);
                }
            }
            if (detector_commands) {
                uint8_t alarm_channels = alarms[first].alarm_channels;
                if (!legacy) alarm_channels |= alarms[STOP_ROUTE_MQ5].alarm_channels;
                send_detector_status(enabled, command.request, alarm_channels);
            }
        }
        stop_phase_t alert = gas_alarm_phase(&alarms[first]);
        stop_phase_t second_alert = legacy ? STOP_READY : gas_alarm_phase(&alarms[STOP_ROUTE_MQ5]);
        if (!enabled && alert == STOP_WARMING) alert = STOP_FAULT;
        update_alert(alert, second_alert, now);
        vTaskDelay(period);
    }
}
