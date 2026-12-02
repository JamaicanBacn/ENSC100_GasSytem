#include <stdint.h>
#include <stdbool.h>
#include "lcd.h"
#include "esp_log.h"
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// Unloaded servo / disconnected test rig only.
#define SERVO_GPIO             GPIO_NUM_18
#define ENCODER_A_GPIO         GPIO_NUM_32
#define ENCODER_B_GPIO         GPIO_NUM_33
#define ENCODER_SW_GPIO        GPIO_NUM_27
#define SWITCH_DEBOUNCE_MS     30
#define LOOP_MS                10
#define LOG_INTERVAL_MS        1000

static const char *TAG = "controller";
typedef struct {
    int position;
    bool stopped;
    int remembered;  // -1 means no saved-position message.
} display_state_t;
static QueueHandle_t display_queue;

#define ENCODER_DETENTS_PER_REV 20
#define EDGES_PER_DETENT       4
#define ENCODER_DIRECTION      1   // Change to -1 to reverse direction.
#define ENCODER_TRAVEL_DEG     360
// Nominal SG90 command range; not a measured shaft angle.
// Calibrate on an unloaded servo before relying on either endpoint.
#define SERVO_TRAVEL_DEG       180

#define PWM_FREQ_HZ            50
#define PWM_BITS               16
#define SERVO_MIN_US           544
#define SERVO_MAX_US           2400

// Automatic motion to a saved nonzero position is disabled on boot.
// Never enable automatic restart on a live heating appliance.
#define BENCH_RESTORE_ON_BOOT  0
#define NVS_STOP_BIT           0x100u

static nvs_handle_t memory_handle;
static bool memory_ready;
static bool have_record;
static uint32_t last_record;

static esp_err_t position_memory_init(int *position, bool *stopped)
{
    *position = 0;
    *stopped = false;
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) return err; // Do not erase unrelated NVS data.
    err = nvs_open("servo_state", NVS_READWRITE, &memory_handle);
    if (err != ESP_OK) return err;
    memory_ready = true;
    uint32_t record = 0;
    err = nvs_get_u32(memory_handle, "command", &record);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    if (record > ENCODER_DETENTS_PER_REV && record != NVS_STOP_BIT) {
        return ESP_ERR_INVALID_STATE;
    }
    have_record = true;
    last_record = record;
    *stopped = record == NVS_STOP_BIT;
    *position = *stopped ? 0 : (int)record;
    return ESP_OK;
}

// Store stop and position together as one NVS key. Only write changed values.
static bool position_memory_save(int position, bool stopped)
{
    if (!memory_ready) return false;
    uint32_t record = stopped ? NVS_STOP_BIT : (uint32_t)position;
    if (have_record && record == last_record) return true;
    esp_err_t err = nvs_set_u32(memory_handle, "command", record);
    if (err == ESP_OK) err = nvs_commit(memory_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS save failed: %s", esp_err_to_name(err));
        return false;
    }
    have_record = true;
    last_record = record;
    ESP_LOGI(TAG, "Saved command: detents=%d stop=%d", position, stopped);
    return true;
}

static portMUX_TYPE encoder_lock = portMUX_INITIALIZER_UNLOCKED;
static int position_detents = 0;
static int edge_accumulator = 0;
static uint8_t previous_state;
static bool emergency_active = false;
static uint32_t encoder_edges = 0;

// Index: previous AB state in bits 3:2, current AB state in bits 1:0.
static const int8_t quadrature_table[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

static uint8_t encoder_state(void)
{
    return (uint8_t)((gpio_get_level(ENCODER_A_GPIO) << 1) |
                     gpio_get_level(ENCODER_B_GPIO));
}

static void encoder_isr(void *arg)
{
    (void)arg;
    portENTER_CRITICAL_ISR(&encoder_lock);
    encoder_edges++;
    uint8_t state = encoder_state();
    uint8_t old = previous_state;
    previous_state = state;

    // Track input state, but discard all movement during a stop.
    if (emergency_active || (old ^ state) == 3) {
        edge_accumulator = 0;
    } else {
        edge_accumulator += ENCODER_DIRECTION *
                            quadrature_table[(old << 2) | state];

        if (edge_accumulator >= EDGES_PER_DETENT) {
            if (position_detents < ENCODER_DETENTS_PER_REV) {
                position_detents++;
            }
            edge_accumulator = 0;
        } else if (edge_accumulator <= -EDGES_PER_DETENT) {
            if (position_detents > 0) {
                position_detents--;
            }
            edge_accumulator = 0;
        }
    }
    portEXIT_CRITICAL_ISR(&encoder_lock);
}

static void encoder_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << ENCODER_A_GPIO) |
                        (1ULL << ENCODER_B_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
    previous_state = encoder_state();
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_A_GPIO, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_B_GPIO, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_set_intr_type(ENCODER_A_GPIO, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_set_intr_type(ENCODER_B_GPIO, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_intr_enable(ENCODER_A_GPIO));
    ESP_ERROR_CHECK(gpio_intr_enable(ENCODER_B_GPIO));
}

static int encoder_get_position(void)
{
    portENTER_CRITICAL(&encoder_lock);
    int position = position_detents;
    portEXIT_CRITICAL(&encoder_lock);
    return position;
}

static void encoder_set_state(bool active, int position)
{
    portENTER_CRITICAL(&encoder_lock);
    emergency_active = active;
    position_detents = active ? 0 : position;
    edge_accumulator = 0;
    previous_state = encoder_state();
    portEXIT_CRITICAL(&encoder_lock);
}

static void switch_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = 1ULL << ENCODER_SW_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
}

static void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_16_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

static void servo_write_us(int pulse_us)
{
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * PWM_FREQ_HZ *
                               (1UL << PWM_BITS)) / 1000000UL);
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

static int position_to_pulse(int detents)
{
    return SERVO_MIN_US +
           detents * (SERVO_MAX_US - SERVO_MIN_US) / ENCODER_DETENTS_PER_REV;
}

static void draw_display(int position, bool stopped, int remembered)
{
    char line[32];
    unsigned angle = (unsigned)((position * SERVO_TRAVEL_DEG + ENCODER_DETENTS_PER_REV / 2) /
                                ENCODER_DETENTS_PER_REV);
    snprintf(line, sizeof(line), "Servo: %3u deg", angle);
    lcd_write_line(0, line);
    if (stopped) {
        lcd_write_line(1, "EMERGENCY STOP");
    } else if (remembered >= 0) {
        unsigned saved_angle = (unsigned)((remembered * SERVO_TRAVEL_DEG +
            ENCODER_DETENTS_PER_REV / 2) / ENCODER_DETENTS_PER_REV);
        snprintf(line, sizeof(line), "Saved: %3u deg", saved_angle);
        lcd_write_line(1, line);
    } else {
        lcd_write_line(1, position == 0 ? "ZERO - COMMAND" : "NORMAL - SET");
    }
}

static void publish_display(int position, bool stopped, int remembered)
{
    if (display_queue != NULL) {
        display_state_t state = { .position = position, .stopped = stopped,
                                  .remembered = remembered };
        xQueueOverwrite(display_queue, &state);
    }
}

static void lcd_task(void *arg)
{
    (void)arg;
    ESP_LOGI("lcd", "Initializing LCD on RS=19 E=21 D4-D7=22,23,25,26");
    esp_err_t result = lcd_init();
    if (result != ESP_OK) {
        ESP_LOGE("lcd", "LCD GPIO init failed: %s; motor control remains active",
                 esp_err_to_name(result));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI("lcd", "LCD init sequence sent (not a hardware acknowledgement)");
    display_state_t state = { .remembered = -1 };
    for (;;) {
        // Refresh periodically even when the knob is idle.
        xQueueReceive(display_queue, &state, pdMS_TO_TICKS(1000));
        draw_display(state.position, state.stopped, state.remembered);
    }
}

static uint32_t get_encoder_edges(void)
{
    portENTER_CRITICAL(&encoder_lock);
    uint32_t edges = encoder_edges;
    portEXIT_CRITICAL(&encoder_lock);
    return edges;
}

static TickType_t delay_ticks(unsigned ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);
    return ticks > 0 ? ticks : 1;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Boot: encoder/servo/LCD bench controller; reset reason=%d",
             (int)esp_reset_reason());
    if (esp_reset_reason() == ESP_RST_BROWNOUT) {
        ESP_LOGW(TAG, "Brownout reset detected: check power supply");
    }
    servo_init();
    servo_write_us(SERVO_MIN_US);
    ESP_LOGI(TAG, "PWM active on GPIO18, startup command %d us", SERVO_MIN_US);

    switch_init();
    encoder_init();

    bool raw_pressed = gpio_get_level(ENCODER_SW_GPIO) == 0;
    bool stable_pressed = raw_pressed;
    int saved_position = 0;
    bool saved_stop = false;
    esp_err_t memory_err = position_memory_init(&saved_position, &saved_stop);
    if (memory_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS load failed: %s; starting stopped",
                 esp_err_to_name(memory_err));
    }
    bool stopped = raw_pressed || saved_stop || memory_err != ESP_OK;
    TickType_t raw_changed = xTaskGetTickCount();

    // Default: remember the old command without reapplying heat at boot.
    int initial_position = (!stopped && BENCH_RESTORE_ON_BOOT) ? saved_position : 0;
    int remembered = (!stopped && have_record && !BENCH_RESTORE_ON_BOOT)
                     ? saved_position : -1;
    encoder_set_state(stopped, initial_position);
    servo_write_us(position_to_pulse(initial_position));
    bool save_pending = false;
    if (stopped && (raw_pressed || memory_err != ESP_OK)) {
        save_pending = !position_memory_save(0, true);
    }
    ESP_LOGI(TAG, "Stored detents=%d, startup detents=%d, stop=%d",
             saved_position, initial_position, stopped);
    if (raw_pressed) {
        ESP_LOGW(TAG, "SW GPIO27 LOW at boot: stop latched. Release, then press again to clear.");
    }
    ESP_LOGI(TAG, "Encoder ready: CLK=32 DT=33 SW=27");

    // LCD never runs in the servo control loop. The one-item mailbox
    // always contains the newest command, and never blocks the controller.
    display_queue = xQueueCreate(1, sizeof(display_state_t));
    if (display_queue == NULL) {
        ESP_LOGE(TAG, "LCD queue allocation failed; continuing without LCD");
    } else {
        publish_display(initial_position, stopped, remembered);
        if (xTaskCreate(lcd_task, "lcd", 3072, NULL, 1, NULL) != pdPASS) {
            ESP_LOGE(TAG, "LCD task creation failed; continuing without LCD");
            vQueueDelete(display_queue);
            display_queue = NULL;
        }
    }

    vTaskPrioritySet(NULL, 2);
    int last_position = initial_position;
    TickType_t last_log = xTaskGetTickCount();
    ESP_LOGI(TAG, "Control loop ready");

    while (1) {
        bool sample = gpio_get_level(ENCODER_SW_GPIO) == 0;
        TickType_t now = xTaskGetTickCount();
        bool state_changed = false;

        if (sample != raw_pressed) {
            raw_pressed = sample;
            raw_changed = now;
        }

        if (raw_pressed != stable_pressed &&
            (now - raw_changed) >= delay_ticks(SWITCH_DEBOUNCE_MS)) {
            stable_pressed = raw_pressed;
            if (stable_pressed) {
                stopped = !stopped;
                encoder_set_state(stopped, 0);
                servo_write_us(SERVO_MIN_US);
                state_changed = true;
                ESP_LOGI(TAG, "Stop %s; command reset to zero",
                         stopped ? "ACTIVE" : "CLEARED");
            }
        }

        int position = stopped ? 0 : encoder_get_position();
        if (state_changed || position != last_position) {
            servo_write_us(position_to_pulse(position));
            remembered = -1;
            publish_display(position, stopped, remembered);
            last_position = position;
            save_pending = !position_memory_save(position, stopped);
        }

        if ((now - last_log) >= delay_ticks(LOG_INTERVAL_MS)) {
            if (save_pending && memory_ready) {
                save_pending = !position_memory_save(last_position, stopped);
            }
            ESP_LOGI(TAG, "CLK=%d DT=%d SW=%d edges=%lu dial=%d deg servo_est=%d deg PWM=%d us stop=%s",
                     gpio_get_level(ENCODER_A_GPIO),
                     gpio_get_level(ENCODER_B_GPIO),
                     gpio_get_level(ENCODER_SW_GPIO),
                     (unsigned long)get_encoder_edges(),
                     position * ENCODER_TRAVEL_DEG / ENCODER_DETENTS_PER_REV,
                     (position * SERVO_TRAVEL_DEG + ENCODER_DETENTS_PER_REV / 2) /
                         ENCODER_DETENTS_PER_REV,
                     position_to_pulse(position), stopped ? "ON" : "OFF");
            last_log = now;
        }
        vTaskDelay(delay_ticks(LOOP_MS));
    }
}
