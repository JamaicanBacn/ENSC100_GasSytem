#include "lcd.h"
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LCD_RS GPIO_NUM_19
#define LCD_EN GPIO_NUM_21
#define LCD_D4 GPIO_NUM_22
#define LCD_D5 GPIO_NUM_23
#define LCD_D6 GPIO_NUM_25
#define LCD_D7 GPIO_NUM_26
#define LCD_COLS 16

static const gpio_num_t data_pins[] = {
    LCD_D4, LCD_D5, LCD_D6, LCD_D7
};

static void wait_ms(unsigned ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);
}

static void write_nibble(uint8_t nibble)
{
    gpio_set_level(LCD_EN, 0);
    for (unsigned i = 0; i < 4; ++i) {
        gpio_set_level(data_pins[i], (nibble >> i) & 1);
    }
    esp_rom_delay_us(3);
    gpio_set_level(LCD_EN, 1);
    esp_rom_delay_us(3);
    gpio_set_level(LCD_EN, 0);
    esp_rom_delay_us(3);
}

static void write_byte(uint8_t value, int rs)
{
    gpio_set_level(LCD_RS, rs);
    esp_rom_delay_us(3);
    write_nibble(value >> 4);
    write_nibble(value & 0x0F);
    esp_rom_delay_us(100);
}

static void command(uint8_t value)
{
    write_byte(value, 0);
    if (value == 0x01 || value == 0x02) {
        wait_ms(5);
    }
}

esp_err_t lcd_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << LCD_RS) | (1ULL << LCD_EN) |
                        (1ULL << LCD_D4) | (1ULL << LCD_D5) |
                        (1ULL << LCD_D6) | (1ULL << LCD_D7),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) return err;

    gpio_set_level(LCD_RS, 0);
    gpio_set_level(LCD_EN, 0);
    for (unsigned i = 0; i < 4; ++i) gpio_set_level(data_pins[i], 0);
    wait_ms(100);

    // Force a known interface state even when the ESP32 was reset
    // independently of the LCD. The first four writes are single nibbles.
    write_nibble(0x03);
    wait_ms(10);
    write_nibble(0x03);
    wait_ms(2);
    write_nibble(0x03);
    wait_ms(2);
    write_nibble(0x02);
    wait_ms(2);

    command(0x28);
    command(0x08);
    command(0x01);
    command(0x06);
    command(0x0C);
    return ESP_OK;
}

void lcd_write_line(unsigned row, const char *text)
{
    if (row > 1 || text == NULL) return;
    command(row == 0 ? 0x80 : 0xC0);
    for (unsigned i = 0; i < LCD_COLS; ++i) {
        uint8_t ch = ' ';
        if (*text != '\0') ch = (uint8_t)*text++;
        write_byte(ch, 1);
    }
}
