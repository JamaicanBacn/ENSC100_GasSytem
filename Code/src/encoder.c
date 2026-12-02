#include "encoder.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "position.h"

#define ENCODER_A_GPIO GPIO_NUM_32
#define ENCODER_B_GPIO GPIO_NUM_33
#define EDGES_PER_DETENT 4
#define ENCODER_DIRECTION 1  // Set to -1 to reverse rotation.

static portMUX_TYPE encoder_lock = portMUX_INITIALIZER_UNLOCKED;
static int position_detents = 0;
static int edge_accumulator = 0;
static uint8_t previous_state;
static bool emergency_active = true;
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

void encoder_init(void)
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
