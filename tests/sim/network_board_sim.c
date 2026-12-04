#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <ucontext.h>
#include "controller.h"
#include "display.h"
#include "encoder.h"
#include "gas_alarm.h"
#include "idf_shim.h"
#include "network_peers.h"
#include "servo.h"
#include "stop_protocol.h"

void app_main(void);

enum board_id { DETECTOR, SERVO, BOARD_COUNT };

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
};
static enum board_id running;
static ucontext_t scheduler;
static TickType_t ticks;
static bool link_available = true;
static bool drop_test_update, drop_test_button, duplicate_test_button;
static unsigned drops, duplicates;
static int raw_mq2 = 600, raw_mq5 = 250;
static unsigned adc_reads, buzzer_rises;
static unsigned link_ups[BOARD_COUNT];
static int requested_detents, pwm_detents;
static bool encoder_blocked;
static const char *lcd_label;

struct sim_queue {
    stop_message_t entries[8];
    unsigned head, count, capacity;
};
static struct sim_queue queues[5];
static unsigned next_queue;

void sim_log(const char *tag, const char *format, ...)
{
    (void)tag;
    if (strcmp(format, "%s") == 0) {
        va_list args;
        va_start(args, format);
        const char *line = va_arg(args, const char *);
        va_end(args);
        const char *expected = running == DETECTOR ? "Servo link up" : "Detector link up";
        if (strcmp(line, expected) == 0) ++link_ups[running];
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
    assert(!memcmp(peer->peer_addr, boards[1 - running].mac, 6));
    memcpy(board->peer, peer->peer_addr, 6);
    board->paired = true;
    return ESP_OK;
}

esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb)
{
    assert(boards[running].paired);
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
    board_t *sender = &boards[running];
    board_t *target = &boards[1 - running];
    stop_message_t packet;
    assert(sender->paired && !memcmp(address, target->mac, 6));
    assert(stop_decode(data, len, &packet));
    ++sender->sends[packet.kind];

    if (packet.kind == STOP_RECEIPT && packet.phase != STOP_READY &&
        packet.phase != STOP_WARMING) {
        assert(running == SERVO && pwm_detents == 0 && encoder_blocked);
    }

    if (!link_available || !target->receive || sender->channel != target->channel) return ESP_OK;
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
    assert(size == sizeof(stop_message_t) && next_queue < sizeof(queues) / sizeof(queues[0]));
    QueueHandle_t q = &queues[next_queue++];
    q->capacity = capacity;
    return q;
}

int xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    assert(wait == 0);
    if (q->count == q->capacity) return pdFALSE;
    q->entries[(q->head + q->count++) % q->capacity] = *(const stop_message_t *)item;
    return pdTRUE;
}

int xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
    assert(wait == 0);
    if (!q->count) return pdFALSE;
    *(stop_message_t *)item = q->entries[q->head];
    q->head = (q->head + 1) % q->capacity;
    --q->count;
    return pdTRUE;
}

TickType_t xTaskGetTickCount(void) { return ticks; }
int64_t esp_timer_get_time(void) { return (int64_t)ticks * 10000; }

void vTaskDelay(TickType_t delay)
{
    assert(delay == 1);
    assert(swapcontext(&boards[running].task, &scheduler) == 0);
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

void servo_init(void)
{
    assert(running == SERVO);
    // Model a separately powered driver retaining its output until commanded.
}

esp_err_t servo_set_position(int position)
{
    assert(!encoder_blocked || position == 0);
    pwm_detents = position;
    return ESP_OK;
}

int servo_pulse_us(int position) { return 544 + 92 * position; }
int servo_angle(int position) { return 9 * position; }

void encoder_init(void) {}

void encoder_set_state(bool stopped, int position)
{
    encoder_blocked = stopped;
    requested_detents = position;
}

encoder_sample_t encoder_sample(void)
{
    return (encoder_sample_t){.position = requested_detents};
}

void display_update(int position, const char *label, int remembered)
{
    (void)remembered;
    assert(position == pwm_detents);
    lcd_label = label;
}

void display_start(int position, const char *label, int remembered)
{
    display_update(position, label, remembered);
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
        for (unsigned i = 0; i < BOARD_COUNT; ++i) {
            running = (enum board_id)i;
            assert(swapcontext(&scheduler, &boards[i].task) == 0);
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
    if (!lcd_label || strcmp(lcd_label, label) != 0) {
        fprintf(stderr, "At tick %u: expected %s, got %s\n",
                (unsigned)ticks, label, lcd_label ? lcd_label : "controls enabled");
    }
    assert(lcd_label && strcmp(lcd_label, label) == 0);
    assert(encoder_blocked && pwm_detents == 0);
}

int main(void)
{
    boards[SERVO].command = (nvs_value_t){0x300, true}; // Legacy saved stops.
    pwm_detents = 9;
    boot(SERVO);
    boot(DETECTOR);
    link_available = false;
    advance(10);
    expect_stop("RETURNING TO 0");
    requested_detents = 3;
    advance(990);
    expect_stop("RETURNING TO 0");
    advance(10);
    assert(!encoder_blocked && lcd_label && !strcmp(lcd_label, "MANUAL - NO LINK"));
    assert(pwm_detents == 0);
    requested_detents = 3;
    advance(90);
    assert(pwm_detents == 3);
    link_available = true;
    advance(500);
    assert(lcd_label && !strcmp(lcd_label, "MANUAL - WARMUP") && pwm_detents == 3);
    requested_detents = 4;
    advance(GAS_WARMUP_MS - ticks * 10);
    assert(adc_reads == 0 && buzzer_rises == 0 && pwm_detents == 4);
    advance(1200);
    assert(!lcd_label && !encoder_blocked);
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
    assert(!lcd_label && boards[SERVO].sends[STOP_RECEIPT] == receipts);

    requested_detents = 6;
    advance(10);
    assert(pwm_detents == 6);
    drop_test_update = true;
    press(DETECTOR);
    assert(!lcd_label && drops == 1);
    advance(200);
    expect_stop("TEST STOP");

    drop_test_button = true;
    duplicate_test_button = true;
    press(SERVO);
    expect_stop("TEST STOP");
    advance(200);
    assert(drops == 2 && duplicates == 1);
    assert(!lcd_label && pwm_detents == 0);
    unsigned buttons = boards[SERVO].sends[STOP_BUTTON];
    advance(2500);
    assert(!lcd_label && boards[SERVO].sends[STOP_BUTTON] == buttons);
    puts("Simulated link: warm-up, peer filtering, dropped start/clear, duplicate clear and resume passed.");

    raw_mq5 = 600;
    unsigned rises = buzzer_rises;
    advance(2200);
    expect_stop("GAS - PRESS ACK");
    assert(buzzer_rises > rises);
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
    assert(lcd_label && !strcmp(lcd_label, "MANUAL - NO LINK"));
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
    press(DETECTOR);
    assert(!lcd_label && pwm_detents == 0);
    puts("Simulated link: real alarm, acknowledgment, detector reboot, safe window and manual reset passed.");

    requested_detents = 5;
    advance(10);
    assert(pwm_detents == 5);
    link_available = false;
    advance(STOP_LINK_TIMEOUT_MS + 100);
    assert(lcd_label && !strcmp(lcd_label, "MANUAL - NO LINK"));
    assert(pwm_detents == 5 && !encoder_blocked);
    requested_detents = 8;
    advance(10);
    assert(pwm_detents == 8);
    unsigned detector_links = link_ups[DETECTOR];
    unsigned servo_links = link_ups[SERVO];
    link_available = true;
    advance(STOP_HEARTBEAT_MS + 100);
    assert(!lcd_label && pwm_detents == 8);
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
    assert(lcd_label && !strcmp(lcd_label, "MANUAL - NO LINK"));
    requested_detents = 5;
    advance(10);
    assert(pwm_detents == 5);
    puts("Simulated servo: power-on and reboot return a previous nonzero command to zero.");
    return 0;
}
