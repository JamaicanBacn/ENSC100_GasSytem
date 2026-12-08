#include "encoder.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "position.h"

#define ENCODER_A_GPIO GPIO_NUM_32
#define ENCODER_B_GPIO GPIO_NUM_35
#define EDGES_PER_DETENT 4
#define ENCODER_DIRECTION 1  // Set to -1 to reverse rotation.

static portMUX_TYPE encoder_lock = portMUX_INITIALIZER_UNLOCKED;
static int position_detents = 0;
static int edge_accumulator = 0;
static uint8_t previous_state;
static bool emergency_active = true;
static uint32_t encoder_edges = 0;

static void log_encoder_inputs(void *arg)
{
    const pcnt_unit_handle_t *counters = arg;
    while (true) {
        int clk_edges, dt_edges;
        ESP_ERROR_CHECK(pcnt_unit_get_count(counters[0], &clk_edges));
        ESP_ERROR_CHECK(pcnt_unit_get_count(counters[1], &dt_edges));
        ESP_LOGI("encoder", "GPIO%d level=%d edges=%d GPIO%d level=%d edges=%d",
                 ENCODER_A_GPIO, gpio_get_level(ENCODER_A_GPIO), clk_edges,
                 ENCODER_B_GPIO, gpio_get_level(ENCODER_B_GPIO), dt_edges);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static pcnt_unit_handle_t start_edge_counter(gpio_num_t pin)
{
    const pcnt_unit_config_t unit = {
        .low_limit = -32768,
        .high_limit = 32767,
        .flags.accum_count = true,
    };
    const pcnt_chan_config_t channel = {
        .edge_gpio_num = pin,
        .level_gpio_num = -1,
    };
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    pcnt_unit_handle_t counter;
    pcnt_channel_handle_t input;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit, &counter));
    ESP_ERROR_CHECK(pcnt_new_channel(counter, &channel, &input));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(input, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                  PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(counter, &filter));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(counter, unit.high_limit));
    ESP_ERROR_CHECK(pcnt_unit_enable(counter));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(counter));
    ESP_ERROR_CHECK(pcnt_unit_start(counter));
    return counter;
}

void encoder_start_input_monitor(void)
{
    static pcnt_unit_handle_t counters[2];
    counters[0] = start_edge_counter(ENCODER_A_GPIO);
    counters[1] = start_edge_counter(ENCODER_B_GPIO);
    if (xTaskCreate(log_encoder_inputs, "encoder_monitor", 3072, counters, 1, NULL) != pdPASS) {
        ESP_LOGE("encoder", "Could not start encoder input logging task");
    }
}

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

void encoder_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << ENCODER_A_GPIO) |
                        (1ULL << ENCODER_B_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
    // GPIO35 needs an external pull-up if the encoder does not drive DT high.
    ESP_ERROR_CHECK(gpio_pullup_en(ENCODER_A_GPIO));
    previous_state = encoder_state();
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_A_GPIO, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_B_GPIO, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_set_intr_type(ENCODER_A_GPIO, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_set_intr_type(ENCODER_B_GPIO, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_intr_enable(ENCODER_A_GPIO));
    ESP_ERROR_CHECK(gpio_intr_enable(ENCODER_B_GPIO));
    ESP_LOGI("encoder", "Encoder inputs: CLK=GPIO%d DT=GPIO%d", ENCODER_A_GPIO, ENCODER_B_GPIO);
}

void encoder_set_state(bool active, int position)
{
    portENTER_CRITICAL(&encoder_lock);
    emergency_active = active;
    position_detents = active ? 0 : position;
    edge_accumulator = 0;
    previous_state = encoder_state();
    portEXIT_CRITICAL(&encoder_lock);
}

encoder_sample_t encoder_sample(void)
{
    portENTER_CRITICAL(&encoder_lock);
    encoder_sample_t sample = {
        .position = position_detents,
        .a = gpio_get_level(ENCODER_A_GPIO),
        .b = gpio_get_level(ENCODER_B_GPIO),
        .edges = encoder_edges,
    };
    portEXIT_CRITICAL(&encoder_lock);
    return sample;
}
