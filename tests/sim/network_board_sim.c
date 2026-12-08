#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <ucontext.h>
#ifdef SIM_HUB_INTEGRATION
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#endif
#include "controller.h"
#include "dashboard_bridge.h"
#include "detector_control.h"
#include "device_presence.h"
#include "encoder.h"
#include "gas_alarm.h"
#include "idf_shim.h"
#include "network_peers.h"
#include "servo.h"
#include "sensor_telemetry.h"
#include "valve_route_memory.h"

void app_main(void);

enum board_id { DETECTOR, SERVO, HUB, BOARD_COUNT };

typedef struct {
    uint32_t value;
    bool saved;
} nvs_value_t;

typedef struct {
    uint8_t mac[6];
    bool wifi_started;
    int channel;
    bool paired;
    uint8_t peer[6];
    esp_now_recv_cb_t receive;
    unsigned sends[STOP_BUTTON + 1];
    bool button_down;
    int gpio[40];
    nvs_value_t session, command;
    ucontext_t task;
    unsigned char stack[65536];
} board_t;

static board_t boards[BOARD_COUNT] = {
    [DETECTOR].mac = DETECTOR_MAC,
    [SERVO].mac = SERVO_MAC,
    [HUB].mac = ROUTING_HUB_MAC,
};
typedef struct {
    ucontext_t task;
    unsigned char stack[65536];
    void (*entry)(void *);
    void *arg;
    bool active;
} bridge_task_t;
static bridge_task_t bridges[BOARD_COUNT];
static enum board_id running;
static ucontext_t scheduler;
static ucontext_t *active_task;
static TickType_t ticks;
static bool link_available = true;
static bool mq2_link_available = true;
static bool drop_test_update, drop_test_button, duplicate_test_button;
static unsigned drops, duplicates;
static int raw_mq2 = 600, raw_mq5 = 250;
static sensor_telemetry_t dashboard_report;
static routed_sensor_report_t channel_reports[STOP_ROUTE_COUNT];
static motor_report_t motor_reports[16];
static device_presence_t usb_devices[2];
static bool usb_hub_on, usb_hears_sensor = true, usb_hears_motor = true;
static unsigned bridged_detector_reports;
static valve_event_t valve_events[16];
static unsigned valve_event_count;
static valve_sensor_t saved_routes[16];
static bool saved_route_present[16];
static valve_route_t route_result;
static unsigned adc_reads, buzzer_rises;
static unsigned link_ups[BOARD_COUNT];
static int requested_detents, pwm_detents, mq5_detents;
static unsigned pwm_outputs;
static bool encoder_blocked;
static const char *servo_status;

struct sim_queue {
    unsigned char entries[32][64];
    unsigned head, count, capacity;
    size_t item_size;
};
static struct sim_queue queues[12];
static unsigned next_queue;

#ifdef SIM_HUB_INTEGRATION
void hub_app_main(void);
static bool radios[BOARD_COUNT] = {true, true, true};

int sim_motor_printf(const char *format, ...) { (void)format; return 0; }
int sim_motor_puts(const char *line) { (void)line; return 0; }
int sim_motor_fflush(FILE *stream) { (void)stream; return 0; }
ssize_t sim_motor_read(int fd, void *buffer, size_t size)
{
    (void)fd;
    (void)buffer;
    (void)size;
    return 0;
}
#endif

void sim_log(const char *tag, const char *format, ...)
{
    (void)tag;
    if (strcmp(format, "%s (route %u)") == 0) {
        va_list args;
        va_start(args, format);
        const char *line = va_arg(args, const char *);
        va_end(args);
        const char *expected = running == DETECTOR ? "Servo link up" : "Detector link up";
        if (strcmp(line, expected) == 0) ++link_ups[running];
    } else if (strcmp(format, "Output %u status: %s") == 0) {
        assert(running == SERVO);
        va_list args;
        va_start(args, format);
        (void)va_arg(args, unsigned);
        const char *status = va_arg(args, const char *);
        va_end(args);
        servo_status = strcmp(status, "READY") == 0 ? NULL : status;
    }
}

const char *esp_err_to_name(esp_err_t err)
{
    return err == ESP_OK ? "ESP_OK" : "simulated error";
}

esp_err_t esp_read_mac(uint8_t *mac, int type)
{
    assert(type == ESP_MAC_WIFI_STA);
    memcpy(mac, boards[running].mac, 6);
    return ESP_OK;
}

esp_err_t esp_netif_init(void) { return ESP_OK; }
esp_err_t esp_event_loop_create_default(void) { return ESP_OK; }

esp_err_t esp_wifi_init(const wifi_init_config_t *config)
{
    assert(!config->nvs_enable);
    return ESP_OK;
}

esp_err_t esp_wifi_set_storage(int storage)
{
    assert(storage == WIFI_STORAGE_RAM);
    return ESP_OK;
}

esp_err_t esp_wifi_set_mode(int mode)
{
    assert(mode == WIFI_MODE_STA);
    return ESP_OK;
}

esp_err_t esp_wifi_start(void)
{
    boards[running].wifi_started = true;
    return ESP_OK;
}

esp_err_t esp_wifi_set_ps(int mode)
{
    assert(mode == WIFI_PS_NONE);
    return ESP_OK;
}

esp_err_t esp_wifi_set_channel(int primary, int secondary)
{
    assert(boards[running].wifi_started && secondary == WIFI_SECOND_CHAN_NONE);
    boards[running].channel = primary;
    return ESP_OK;
}

esp_err_t esp_now_init(void)
{
    assert(boards[running].channel == STOP_LINK_CHANNEL);
    return ESP_OK;
}

esp_err_t esp_now_add_peer(const esp_now_peer_info_t *peer)
{
    board_t *board = &boards[running];
    assert(peer->channel == board->channel && peer->ifidx == WIFI_IF_STA);
    if (peer->peer_addr[0] == 255) return ESP_OK; // Dashboard broadcast peer.
    assert(running != HUB);
    assert(!memcmp(peer->peer_addr, boards[1 - running].mac, 6));
    if (board->paired) return ESP_ERR_ESPNOW_EXIST;
    memcpy(board->peer, peer->peer_addr, 6);
    board->paired = true;
    return ESP_OK;
}

esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb)
{
    assert(boards[running].paired || running == HUB);
    boards[running].receive = cb;
    return ESP_OK;
}

static void deliver(board_t *target, const uint8_t *source, const uint8_t *data, size_t len)
{
    esp_now_recv_info_t info = {.src_addr = source};
    target->receive(&info, data, (int)len);
}

esp_err_t esp_now_send(const uint8_t *address, const uint8_t *data, size_t len)
{
#ifdef SIM_HUB_INTEGRATION
    if (!radios[running]) return ESP_OK;
    if (address[0] == 255) {
        for (unsigned i = 0; i < BOARD_COUNT; ++i) {
            board_t *target = &boards[i];
            if (i != running && radios[i] && target->receive && target->channel == boards[running].channel) {
                deliver(target, boards[running].mac, data, len);
            }
        }
        return ESP_OK;
    }
    assert(running != HUB);
    if (!radios[1 - running]) return ESP_OK;
#endif
    if (address[0] == 255) {
        assert(running == DETECTOR);
        stop_message_t alarm;
        routed_sensor_report_t report;
        detector_control_t mode;
        if (valve_alarm_decode(data, len, &alarm)) {
            // The servo callback receives direct snapshots below.
        } else if (routed_sensor_decode(data, len, &report)) {
            channel_reports[report.route] = report;
        } else if (detector_control_decode(data, len, true, &mode)) {
            assert(!memcmp(mode.mac, boards[DETECTOR].mac, sizeof(mode.mac)));
        } else {
            assert(sensor_telemetry_decode(data, len, &dashboard_report));
        }
        if (usb_hub_on && usb_hears_sensor) {
            device_presence_observe(usb_devices, 2, 'S', boards[DETECTOR].mac, ticks * 10);
        }
        if (link_available && boards[SERVO].receive) {
            deliver(&boards[SERVO], boards[DETECTOR].mac, data, len);
        }
        return ESP_OK;
    }
    board_t *sender = &boards[running];
    board_t *target = &boards[1 - running];
    stop_message_t packet;
    assert(sender->paired && !memcmp(address, target->mac, 6));
    assert(stop_decode(data, len, &packet));
    ++sender->sends[packet.kind];

    if (packet.kind == STOP_RECEIPT && packet.phase != STOP_READY &&
        packet.phase != STOP_WARMING) {
        assert(running == SERVO);
        assert(packet.route == STOP_ROUTE_MQ5 ? mq5_detents == 0 : pwm_detents == 0);
        if (packet.route == STOP_ROUTE_LEGACY) assert(encoder_blocked);
    }

    if (!link_available || !target->receive || sender->channel != target->channel ||
        (packet.route == STOP_ROUTE_MQ2 && !mq2_link_available)) return ESP_OK;
    if ((packet.kind == STOP_UPDATE && packet.phase == STOP_TEST && drop_test_update) ||
        (packet.kind == STOP_BUTTON && packet.phase == STOP_TEST && drop_test_button)) {
        if (packet.kind == STOP_UPDATE) drop_test_update = false;
        else drop_test_button = false;
        ++drops;
        return ESP_OK;
    }

    deliver(target, sender->mac, data, len);
    if (packet.kind == STOP_BUTTON && packet.phase == STOP_TEST && duplicate_test_button) {
        duplicate_test_button = false;
        deliver(target, sender->mac, data, len);
        ++duplicates;
    }
    return ESP_OK;
}

QueueHandle_t xQueueCreate(unsigned capacity, size_t size)
{
    assert(capacity <= sizeof(queues[0].entries) / sizeof(queues[0].entries[0]));
    assert(size <= sizeof(queues[0].entries[0]) && next_queue < sizeof(queues) / sizeof(queues[0]));
    QueueHandle_t q = &queues[next_queue++];
    q->capacity = capacity;
    q->item_size = size;
    return q;
}

int xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    assert(wait == 0);
    if (q->count == q->capacity) return pdFALSE;
    memcpy(q->entries[(q->head + q->count++) % q->capacity], item, q->item_size);
    return pdTRUE;
}

int xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
    TickType_t started = ticks;
    while (!q->count && ticks - started < wait) {
        assert(swapcontext(active_task, &scheduler) == 0);
    }
    if (!q->count) return pdFALSE;
    memcpy(item, q->entries[q->head], q->item_size);
    q->head = (q->head + 1) % q->capacity;
    --q->count;
    return pdTRUE;
}

void vQueueDelete(QueueHandle_t q) { q->count = 0; }

static void bridge_entry(unsigned id)
{
    bridges[id].entry(bridges[id].arg);
    bridges[id].active = false;
}

int xTaskCreate(void (*entry)(void *), const char *name, unsigned size,
                void *arg, unsigned priority, void *handle)
{
    (void)name;
    (void)size;
    (void)priority;
    (void)handle;
    bridge_task_t *task = &bridges[running];
    assert(!task->active && getcontext(&task->task) == 0);
    task->task.uc_stack.ss_sp = task->stack;
    task->task.uc_stack.ss_size = sizeof(task->stack);
    task->task.uc_link = &scheduler;
    task->entry = entry;
    task->arg = arg;
    task->active = true;
    makecontext(&task->task, (void (*)(void))bridge_entry, 1, (unsigned)running);
    return pdPASS;
}

TickType_t xTaskGetTickCount(void) { return ticks; }
int64_t esp_timer_get_time(void) { return (int64_t)ticks * 10000; }

void vTaskDelay(TickType_t delay)
{
    assert(delay == 1);
    assert(swapcontext(active_task, &scheduler) == 0);
}

void vTaskPrioritySet(void *task, unsigned priority)
{
    assert(running == SERVO && !task && priority == 2);
}

esp_err_t gpio_config(const gpio_config_t *config)
{
    if (config->mode == GPIO_MODE_INPUT) {
        assert(config->pin_bit_mask == (UINT64_C(1) << GPIO_NUM_27));
        assert(config->pull_up_en == GPIO_PULLUP_ENABLE);
    } else {
        assert(running == DETECTOR && config->mode == GPIO_MODE_OUTPUT);
        assert(!boards[DETECTOR].gpio[GPIO_NUM_4]);
    }
    return ESP_OK;
}

int gpio_get_level(int pin)
{
    assert(pin == GPIO_NUM_27);
    return !boards[running].button_down;
}

esp_err_t gpio_set_level(int pin, int level)
{
    assert(running == DETECTOR);
    if (pin == GPIO_NUM_4 && level && !boards[running].gpio[pin]) ++buzzer_rises;
    boards[running].gpio[pin] = level;
    return ESP_OK;
}

esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *config,
                              adc_oneshot_unit_handle_t *handle)
{
    assert(running == DETECTOR && config->unit_id == ADC_UNIT_1);
    *handle = ADC_UNIT_1;
    return ESP_OK;
}

esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t handle, int channel,
                                     const adc_oneshot_chan_cfg_t *config)
{
    assert(handle == ADC_UNIT_1 && config->bitwidth == ADC_BITWIDTH_12);
    assert(config->atten == ADC_ATTEN_DB_12);
    assert(channel == ADC_CHANNEL_6 || channel == ADC_CHANNEL_7);
    return ESP_OK;
}

esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t handle, int channel, int *value)
{
    assert(running == DETECTOR && handle == ADC_UNIT_1);
    assert(boards[DETECTOR].gpio[GPIO_NUM_16] && boards[DETECTOR].gpio[GPIO_NUM_17]);
    assert(channel == ADC_CHANNEL_6 || channel == ADC_CHANNEL_7);
    ++adc_reads;
    *value = channel == ADC_CHANNEL_6 ? raw_mq2 : raw_mq5;
    return ESP_OK;
}

esp_err_t nvs_flash_init(void) { return ESP_OK; }

esp_err_t nvs_open(const char *name, int mode, nvs_handle_t *handle)
{
    assert(mode == NVS_READWRITE);
    assert(!strcmp(name, running == DETECTOR ? "gas_alarm" : "servo_state"));
    *handle = running;
    return ESP_OK;
}

esp_err_t nvs_commit(nvs_handle_t handle)
{
    assert(handle == (int)running);
    return ESP_OK;
}

void nvs_close(nvs_handle_t handle)
{
    assert(handle == DETECTOR);
}

static nvs_value_t *nvs_counter(nvs_handle_t handle, const char *key)
{
    assert(handle == (int)running);
    assert(!strcmp(key, handle == DETECTOR ? "session" : "command"));
    return handle == DETECTOR ? &boards[DETECTOR].session : &boards[SERVO].command;
}

esp_err_t nvs_get_u32(nvs_handle_t handle, const char *key, uint32_t *value)
{
    const nvs_value_t *entry = nvs_counter(handle, key);
    *value = entry->value;
    return entry->saved ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}

esp_err_t nvs_set_u32(nvs_handle_t handle, const char *key, uint32_t value)
{
    *nvs_counter(handle, key) = (nvs_value_t){value, true};
    return ESP_OK;
}

void servo_init(unsigned outputs)
{
    assert(running == SERVO);
    pwm_outputs = outputs;
    // Model a separately powered driver retaining its output until commanded.
}

esp_err_t servo_set_position(unsigned output, int position)
{
    assert(pwm_outputs & (1U << output));
    if (encoder_blocked) {
        int previous = network_has_sensor_routes() && output == MQ5_SERVO_OUTPUT ? mq5_detents : pwm_detents;
        assert(position == 0 || position == previous - 1);
    }
    if (network_has_sensor_routes() && output == MQ5_SERVO_OUTPUT) {
        mq5_detents = position;
    } else {
        pwm_detents = position;
    }
    return ESP_OK;
}

int servo_pulse_us(int position) { return 544 + 92 * position; }
int servo_angle(int position) { return 9 * position; }

void encoder_init(void) {}

esp_err_t dashboard_bridge_start(const uint8_t motor_mac[6])
{
    assert(!memcmp(motor_mac, boards[SERVO].mac, 6));
    return ESP_OK;
}

void dashboard_bridge_receive(const uint8_t sender[6], const uint8_t *data, size_t size)
{
    if (memcmp(sender, boards[DETECTOR].mac, 6) != 0) return;
    sensor_telemetry_t detector;
    routed_sensor_report_t channel;
    valve_event_t event = {0};
    if (valve_alarm_decode(data, size, &event.data.alarm)) {
        assert(valve_event_count < sizeof(valve_events) / sizeof(valve_events[0]));
        memcpy(event.sender, sender, 6);
        valve_events[valve_event_count++] = event;
    }
    if (sensor_telemetry_decode(data, size, &detector) || routed_sensor_decode(data, size, &channel)) {
        ++bridged_detector_reports;
    }
}

esp_err_t dashboard_bridge_enable_motor_broadcast(void) { return ESP_OK; }

void dashboard_bridge_update_motor(motor_report_t report)
{
    uint8_t bytes[MOTOR_TELEMETRY_SIZE];
    motor_report_encode(report, bytes);
    assert(report.output < 16);
    assert(motor_report_decode(bytes, sizeof(bytes), &motor_reports[report.output]));
    if (usb_hub_on && usb_hears_motor) {
        device_presence_observe(usb_devices, 2, 'M', boards[SERVO].mac, ticks * 10);
    }
}

bool dashboard_bridge_next_valve_event(valve_event_t *event)
{
    if (!valve_event_count) return false;
    *event = valve_events[0];
    memmove(valve_events, valve_events + 1, --valve_event_count * sizeof(*event));
    return true;
}

void dashboard_bridge_report_route(valve_route_t route)
{
    uint8_t packet[VALVE_ROUTE_SIZE];
    valve_route_t decoded;
    valve_route_encode(route, true, packet);
    assert(valve_route_decode(packet, sizeof(packet), true, &decoded));
    if (route.request) route_result = decoded;
}

esp_err_t valve_route_load(unsigned output, valve_sensor_t *sensor)
{
    if (!saved_route_present[output]) return ESP_ERR_NVS_NOT_FOUND;
    *sensor = saved_routes[output];
    return ESP_OK;
}

esp_err_t valve_route_save(unsigned output, valve_sensor_t sensor)
{
    saved_routes[output] = sensor;
    saved_route_present[output] = true;
    return ESP_OK;
}

void encoder_set_state(bool stopped, int position)
{
    encoder_blocked = stopped;
    requested_detents = position;
}

encoder_sample_t encoder_sample(void)
{
    return (encoder_sample_t){.position = requested_detents};
}

static void boot(enum board_id id)
{
    board_t *board = &boards[id];
    board->wifi_started = false;
    board->channel = 0;
    board->paired = false;
    board->receive = NULL;
    board->button_down = false;
    assert(getcontext(&board->task) == 0);
    board->task.uc_stack.ss_sp = board->stack;
    board->task.uc_stack.ss_size = sizeof(board->stack);
    board->task.uc_link = &scheduler;
    makecontext(&board->task, id == DETECTOR ? app_main : controller_run, 0);
}

static void advance(unsigned ms)
{
    assert(ms % 10 == 0);
    for (unsigned elapsed = 0; elapsed < ms; elapsed += 10, ++ticks) {
        for (unsigned i = 0; i < HUB; ++i) {
            running = (enum board_id)i;
            active_task = &boards[i].task;
            assert(swapcontext(&scheduler, active_task) == 0);
        }
        for (unsigned i = 0; i < BOARD_COUNT; ++i) {
            if (!bridges[i].active) continue;
            running = (enum board_id)i;
            active_task = &bridges[i].task;
            assert(swapcontext(&scheduler, active_task) == 0);
        }
    }
}

static void press(enum board_id id)
{
    boards[id].button_down = true;
    advance(50);
    boards[id].button_down = false;
    advance(50);
}

static void expect_stop(const char *label)
{
    if (!servo_status || strcmp(servo_status, label) != 0) {
        fprintf(stderr, "At tick %u: expected %s, got %s\n",
                (unsigned)ticks, label, servo_status ? servo_status : "controls enabled");
    }
    assert(servo_status && strcmp(servo_status, label) == 0);
    assert(encoder_blocked && pwm_detents == 0);
}

static void assign_valve(unsigned output, valve_sensor_t sensor, valve_route_result_t expected)
{
    static uint32_t request;
    valve_route_t route = {.output = output, .sensor = sensor, .request = ++request};
    memcpy(route.motor, boards[SERVO].mac, sizeof(route.motor));
    uint8_t packet[VALVE_ROUTE_SIZE];
    valve_event_t event = {.assignment = true};
    valve_route_encode(route, false, packet);
    assert(valve_route_decode(packet, sizeof(packet), false, &event.data.route));
    valve_events[valve_event_count++] = event;
    advance(20);
    assert(route_result.request == request && route_result.result == expected);
}

static void test_routed_outputs(void)
{
    boot(SERVO);
    boot(DETECTOR);
    advance(GAS_WARMUP_MS + 2200);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_READY);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_READY);
    assert(channel_reports[STOP_ROUTE_MQ2].servo_state == SENSOR_SERVO_APPLIED);
    assert(channel_reports[STOP_ROUTE_MQ5].servo_state == SENSOR_SERVO_APPLIED);
    assert(bridged_detector_reports > 0);
    assert(motor_reports[MQ2_SERVO_OUTPUT].flags == (MOTOR_DRIVER_READY | MOTOR_DETECTOR_ONLINE));
    assert(motor_reports[MQ2_SERVO_OUTPUT].pulse_us == servo_pulse_us(0));
    assert(channel_reports[STOP_ROUTE_MQ2].output == MQ2_SERVO_OUTPUT);
    assert(channel_reports[STOP_ROUTE_MQ5].output == MQ5_SERVO_OUTPUT);
    assert(!memcmp(channel_reports[STOP_ROUTE_MQ2].servo_mac, boards[SERVO].mac, 6));
    requested_detents = 6;
    advance(10);
    assert(pwm_detents == 6 && mq5_detents == 6);

    raw_mq2 = 1199;
    raw_mq5 = 1199;
    advance(2200);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_READY);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_READY);
    assert(pwm_detents == 6 && mq5_detents == 6);

    raw_mq2 = 1200;
    advance(2200);
    assert(pwm_detents == 0 && mq5_detents == 6 && !encoder_blocked);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_GAS);
    // The detector can publish a pending receipt while the servo is still moving.
    advance(STOP_HEARTBEAT_MS);
    assert(channel_reports[STOP_ROUTE_MQ2].servo_state == SENSOR_SERVO_APPLIED);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_READY);
    assert(motor_reports[MQ2_SERVO_OUTPUT].flags & MOTOR_STOPPED);
    assert(!(motor_reports[MQ5_SERVO_OUTPUT].flags & MOTOR_STOPPED));
    assert(motor_reports[MQ5_SERVO_OUTPUT].pulse_us == servo_pulse_us(6));

    // A separate stop must also latch, and the first motor must stay stopped.
    raw_mq5 = 1200;
    advance(2200);
    assert(pwm_detents == 0 && mq5_detents == 0 && encoder_blocked);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_GAS);
    advance(STOP_HEARTBEAT_MS);
    assert(channel_reports[STOP_ROUTE_MQ5].servo_state == SENSOR_SERVO_APPLIED);
    press(SERVO);

    raw_mq2 = 901;
    advance(GAS_CLEAR_MS + 2200);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_ACKNOWLEDGED);
    raw_mq2 = 900;
    advance(GAS_CLEAR_MS + 2200);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_RESET_READY);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_ACKNOWLEDGED);
    press(DETECTOR);
    advance(1100);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_READY);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_ACKNOWLEDGED);
    assert(pwm_detents == 0 && mq5_detents == 0 && !encoder_blocked);
    requested_detents = 7;
    advance(10);
    assert(pwm_detents == 7 && mq5_detents == 0);

    mq2_link_available = false;
    advance(STOP_LINK_TIMEOUT_MS + 1100);
    assert(channel_reports[STOP_ROUTE_MQ2].servo_state == SENSOR_SERVO_OFFLINE);
    assert(channel_reports[STOP_ROUTE_MQ5].servo_state == SENSOR_SERVO_APPLIED);
    assert(!(motor_reports[MQ2_SERVO_OUTPUT].flags & MOTOR_DETECTOR_ONLINE));
    assert(motor_reports[MQ5_SERVO_OUTPUT].flags & MOTOR_DETECTOR_ONLINE);
    puts("Routed outputs: 1199 ready, 1200 trips, 901 holds, 900 allows reset; independent stops and link timeout passed.");

    mq2_link_available = true;
    assign_valve(MQ5_SERVO_OUTPUT, (valve_sensor_t){0}, VALVE_ROUTE_STOP_LATCHED);
    assign_valve(MQ2_SERVO_OUTPUT, (valve_sensor_t){0}, VALVE_ROUTE_APPLIED);
    raw_mq2 = 1600;
    advance(2200);
    assert(channel_reports[STOP_ROUTE_MQ2].phase == STOP_GAS && pwm_detents == 7);
    raw_mq5 = 200;
    advance(GAS_CLEAR_MS + 2200);
    press(DETECTOR);
    advance(1200);
    assert(channel_reports[STOP_ROUTE_MQ5].phase == STOP_READY);

    valve_sensor_t sensor = {.channel = STOP_ROUTE_MQ5};
    memcpy(sensor.mac, boards[DETECTOR].mac, sizeof(sensor.mac));
    assign_valve(MQ2_SERVO_OUTPUT, sensor, VALVE_ROUTE_APPLIED);
    assert(pwm_detents == 6);
    advance(1200);
    assert(pwm_detents == 0);
    requested_detents = 5;
    advance(10);
    assert(pwm_detents == 5);
    boot(SERVO);
    advance(2500);
    requested_detents = 6;
    advance(10);
    assert(pwm_detents == 6);
    raw_mq5 = 1200;
    advance(2200);
    assert(pwm_detents == 0 && mq5_detents == 0);
    assert(motor_reports[MQ2_SERVO_OUTPUT].state == MOTOR_STATE_SENSOR_STOP);
    assign_valve(MQ2_SERVO_OUTPUT, (valve_sensor_t){0}, VALVE_ROUTE_STOP_LATCHED);
    puts("Valve routing: monitor only, alternate sensor, saved binding, and active stop checks passed.");

    // The simulated USB hub has not participated in either the assignment or alarm delivery.
    assert(!usb_devices[0].kind && !usb_devices[1].kind);
    usb_hub_on = true;
    advance(1200);
    device_presence_t *sensor_presence = usb_devices[0].kind == 'S' ? &usb_devices[0] : &usb_devices[1];
    device_presence_t *motor_presence = usb_devices[0].kind == 'M' ? &usb_devices[0] : &usb_devices[1];
    assert(sensor_presence->online && motor_presence->online && sensor_presence != motor_presence);
    assert(motor_reports[MQ2_SERVO_OUTPUT].state == MOTOR_STATE_SENSOR_STOP);

    usb_hears_sensor = false;
    advance(DEVICE_PRESENCE_MS + 100);
    assert(device_presence_expire(sensor_presence, ticks * 10));
    assert(!device_presence_expire(motor_presence, ticks * 10));
    usb_hears_sensor = true;
    usb_hears_motor = false;
    advance(DEVICE_PRESENCE_MS + 100);
    assert(sensor_presence->online && !device_presence_expire(sensor_presence, ticks * 10));
    assert(device_presence_expire(motor_presence, ticks * 10));
    usb_hears_motor = true;
    advance(1200);
    assert(motor_presence->online && sensor_presence->online);
    puts("USB hub: late discovery, independent offline detection, and device rejoin passed.");
}

#ifdef SIM_HUB_INTEGRATION
static int dashboard_integration(int controls)
{
    assert(fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK) == 0);
    assert(fcntl(controls, F_SETFL, O_NONBLOCK) == 0);
    boot(SERVO);
    boot(DETECTOR);
    advance(GAS_WARMUP_MS + 2200);
    requested_detents = 6;
    advance(1200);
    TickType_t button_release = 0;

    for (;;) {
        char action;
        ssize_t received;
        while ((received = read(controls, &action, 1)) == 1) {
            switch (action) {
            case 'H':
                if (!bridges[HUB].active) {
                    running = HUB;
                    hub_app_main();
                }
                break;
            case 'G': raw_mq2 = GAS_TRIP_ADC; break;
            case 'g': raw_mq2 = GAS_CLEAR_ADC; break;
            case 'x':
                assert(!boards[DETECTOR].gpio[GPIO_NUM_16] && !boards[DETECTOR].gpio[GPIO_NUM_17]);
                break;
            case 'y':
                assert(boards[DETECTOR].gpio[GPIO_NUM_16] && boards[DETECTOR].gpio[GPIO_NUM_17]);
                break;
            case 'A': boards[DETECTOR].button_down = true; button_release = ticks + 10; break;
            case 'S': radios[DETECTOR] = false; break;
            case 's': radios[DETECTOR] = true; break;
            case 'M': radios[SERVO] = false; break;
            case 'm': radios[SERVO] = true; break;
            default: assert(false);
            }
        }
        if (received == 0) return 0;
        assert(errno == EAGAIN || errno == EWOULDBLOCK);
        for (unsigned i = 0; i < 10; ++i) {
            if (button_release && ticks >= button_release) {
                boards[DETECTOR].button_down = false;
                button_release = 0;
            }
            advance(10);
        }
        nanosleep(&(const struct timespec){.tv_nsec = 10000000}, NULL);
    }
}
#endif

int main(int argc, char **argv)
{
#ifdef SIM_HUB_INTEGRATION
    if (argc == 2) return dashboard_integration(atoi(argv[1]));
#else
    (void)argc;
    (void)argv;
#endif
    if (network_has_sensor_routes()) {
        test_routed_outputs();
        return 0;
    }
    boards[SERVO].command = (nvs_value_t){0x300, true}; // Legacy saved stops.
    pwm_detents = 9;
    boot(SERVO);
    boot(DETECTOR);
    link_available = false;
    advance(10);
    expect_stop("RETURNING TO 0");
    assert(dashboard_report.phase == STOP_WARMING &&
           dashboard_report.mq2_adc == SENSOR_ADC_UNAVAILABLE &&
           dashboard_report.mq5_adc == SENSOR_ADC_UNAVAILABLE);
    requested_detents = 3;
    advance(990);
    expect_stop("RETURNING TO 0");
    advance(10);
    assert(!encoder_blocked && servo_status && !strcmp(servo_status, "MANUAL - NO LINK"));
    assert(pwm_detents == 0);
    requested_detents = 3;
    advance(90);
    assert(pwm_detents == 3);
    link_available = true;
    advance(500);
    assert(servo_status && !strcmp(servo_status, "MANUAL - WARMUP") && pwm_detents == 3);
    requested_detents = 4;
    advance(GAS_WARMUP_MS - ticks * 10);
    assert(adc_reads == 0 && buzzer_rises == 0 && pwm_detents == 4);
    advance(1200);
    assert(!servo_status && !encoder_blocked);
    assert(link_ups[DETECTOR] && link_ups[SERVO]);

    // Unpaired frames must not reach the servo application.
    const uint8_t stranger[] = {0x02, 0, 0, 0, 0, 3};
    stop_message_t foreign = {.kind = STOP_UPDATE, .phase = STOP_GAS,
                              .session = 2, .revision = 1, .event = 1};
    uint8_t packet[STOP_PACKET_SIZE];
    stop_encode(foreign, packet);
    deliver(&boards[SERVO], stranger, packet, sizeof(packet));
    unsigned receipts = boards[SERVO].sends[STOP_RECEIPT];
    advance(30);
    assert(!servo_status && boards[SERVO].sends[STOP_RECEIPT] == receipts);

    requested_detents = 6;
    advance(10);
    assert(pwm_detents == 6);
    drop_test_update = true;
    press(DETECTOR);
    assert(!servo_status && drops == 1);
    advance(200);
    assert(servo_status && strcmp(servo_status, "TEST STOP") == 0);
    assert(encoder_blocked && pwm_detents > 0 && pwm_detents < 6);
    unsigned output = network_routes[STOP_ROUTE_LEGACY].output;
    assert(motor_reports[output].state == MOTOR_STATE_HOMING);
    int closing_position = pwm_detents;
    advance(50);
    assert(pwm_detents == closing_position - 1);
    advance(300);
    expect_stop("TEST STOP");
    assert(motor_reports[output].state == MOTOR_STATE_SENSOR_STOP);
    puts("Simulated stop: immediate encoder lock, paced motion, and final zero command passed.");

    drop_test_button = true;
    duplicate_test_button = true;
    press(SERVO);
    expect_stop("TEST STOP");
    advance(200);
    assert(drops == 2 && duplicates == 1);
    assert(!servo_status && pwm_detents == 0);
    unsigned buttons = boards[SERVO].sends[STOP_BUTTON];
    advance(2500);
    assert(!servo_status && boards[SERVO].sends[STOP_BUTTON] == buttons);
    puts("Simulated link: warm-up, peer filtering, dropped start/clear, duplicate clear and resume passed.");

    raw_mq5 = 1200;
    unsigned rises = buzzer_rises;
    advance(2200);
    expect_stop("GAS - PRESS ACK");
    assert(buzzer_rises > rises);
    assert(dashboard_report.phase == STOP_GAS && dashboard_report.alarm_channels == SENSOR_MQ5);
    assert(dashboard_report.mq2_adc == 600 && dashboard_report.mq5_adc == 1200);
    press(SERVO);
    expect_stop("GAS ACK - WAIT");
    assert(!boards[DETECTOR].gpio[GPIO_NUM_4]);
    assert(boards[DETECTOR].gpio[GPIO_NUM_2]);
    press(DETECTOR);
    expect_stop("GAS ACK - WAIT");

    link_available = false;
    advance(STOP_LINK_TIMEOUT_MS + 100);
    expect_stop("STOP - NO LINK");
    press(SERVO); // A stop survives link loss within one run.
    expect_stop("STOP - NO LINK");
    boot(SERVO);
    advance(1100);
    assert(servo_status && !strcmp(servo_status, "MANUAL - NO LINK"));
    assert(!encoder_blocked && pwm_detents == 0);
    requested_detents = 6;
    advance(10);
    assert(pwm_detents == 6);

    link_available = true;
    advance(STOP_HEARTBEAT_MS + 100);
    expect_stop("GAS ACK - WAIT");
    rises = buzzer_rises;
    boards[DETECTOR].gpio[GPIO_NUM_4] = 1;
    boot(DETECTOR);
    advance(GAS_WARMUP_MS);
    expect_stop("STOP - WARMUP");
    assert(boards[DETECTOR].session.value == 2);
    assert(!boards[DETECTOR].gpio[GPIO_NUM_4] && buzzer_rises == rises);
    advance(2000);
    expect_stop("GAS - PRESS ACK");
    assert(buzzer_rises > rises);
    raw_mq5 = 200;
    press(DETECTOR);
    expect_stop("GAS ACK - WAIT");
    advance(GAS_CLEAR_MS + 1500);
    expect_stop("GAS RESET READY");
    assert(dashboard_report.alarm_channels == SENSOR_MQ5 && dashboard_report.mq5_adc == 200);
    press(DETECTOR);
    assert(!servo_status && pwm_detents == 0);
    puts("Simulated link: real alarm, acknowledgment, detector reboot, safe window and manual reset passed.");

    raw_mq5 = 1200;
    rises = buzzer_rises;
    advance(2200);
    expect_stop("GAS - PRESS ACK");
    assert(buzzer_rises > rises);
    press(DETECTOR);
    expect_stop("GAS ACK - WAIT");
    raw_mq5 = 200;
    advance(GAS_CLEAR_MS + 1500);
    expect_stop("GAS RESET READY");
    raw_mq5 = 1200;
    rises = buzzer_rises;
    advance(2200);
    expect_stop("GAS - PRESS ACK");
    assert(buzzer_rises > rises);
    press(DETECTOR);
    expect_stop("GAS ACK - WAIT");
    rises = buzzer_rises;
    advance(GAS_ACK_SILENCE_MS + 1500);
    expect_stop("GAS - PRESS ACK");
    assert(buzzer_rises > rises);
    raw_mq5 = 200;
    press(DETECTOR);
    advance(GAS_CLEAR_MS + 1500);
    expect_stop("GAS RESET READY");
    press(DETECTOR);
    assert(!servo_status);
    puts("Simulated alarm: buzzer returned after reset, a renewed trip, and sustained gas counts.");

    requested_detents = 5;
    advance(10);
    assert(pwm_detents == 5);
    link_available = false;
    advance(STOP_LINK_TIMEOUT_MS + 100);
    assert(servo_status && !strcmp(servo_status, "MANUAL - NO LINK"));
    assert(pwm_detents == 5 && !encoder_blocked);
    requested_detents = 8;
    advance(10);
    assert(pwm_detents == 8);
    unsigned detector_links = link_ups[DETECTOR];
    unsigned servo_links = link_ups[SERVO];
    link_available = true;
    advance(STOP_HEARTBEAT_MS + 100);
    assert(!servo_status && pwm_detents == 8);
    assert(link_ups[DETECTOR] == detector_links + 1);
    assert(link_ups[SERVO] == servo_links + 1);
    puts("Simulated link: offline manual movement, fresh boot, and live stops after reconnect passed.");

    link_available = false;
    boot(SERVO);
    advance(100);
    expect_stop("RETURNING TO 0");
    requested_detents = 7;
    advance(900);
    expect_stop("RETURNING TO 0");
    advance(10);
    assert(!encoder_blocked && pwm_detents == 0);
    assert(servo_status && !strcmp(servo_status, "MANUAL - NO LINK"));
    requested_detents = 5;
    advance(10);
    assert(pwm_detents == 5);
    puts("Simulated servo: power-on and reboot return a previous nonzero command to zero.");
    return 0;
}
