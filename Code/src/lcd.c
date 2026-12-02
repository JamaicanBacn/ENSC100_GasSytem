#include "lcd.h"
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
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

static void write_nibble(uint8_t nibble)
{
    for (unsigned i = 0; i < 4; ++i) {
        gpio_set_level(data_pins[i], (nibble >> i) & 1);
    }
    esp_rom_delay_us(1);
    gpio_set_level(LCD_EN, 1);
    esp_rom_delay_us(1);
    gpio_set_level(LCD_EN, 0);
    esp_rom_delay_us(1);
}

static void write_byte(uint8_t value, int rs)
{
    gpio_set_level(LCD_RS, rs);
    write_nibble(value >> 4);
    write_nibble(value & 0x0F);
    esp_rom_delay_us(50);
}

static void command(uint8_t value)
{
    write_byte(value, 0);
    if (value == 0x01 || value == 0x02) {
        esp_rom_delay_us(2000);
    }
}

void lcd_init(void)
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
    ESP_ERROR_CHECK(gpio_config(&config));
    gpio_set_level(LCD_RS, 0);
    gpio_set_level(LCD_EN, 0);

    // HD44780 initialization sequence, including recovery from 8-bit mode.
    vTaskDelay(pdMS_TO_TICKS(50) + 1);
    write_nibble(0x03);
    esp_rom_delay_us(5000);
    write_nibble(0x03);
    esp_rom_delay_us(200);
    write_nibble(0x03);
    esp_rom_delay_us(200);
    write_nibble(0x02);
    esp_rom_delay_us(200);

    command(0x28); // 4-bit, 2 lines, 5x8 font
    command(0x08); // display off
    command(0x01); // clear
    command(0x06); // increment cursor
    command(0x0C); // display on, cursor off
}

void lcd_write_line(unsigned row, const char *text)
{
    if (row > 1) return;
    command(row == 0 ? 0x80 : 0xC0);
    for (unsigned i = 0; i < LCD_COLS; ++i) {
        uint8_t ch = ' ';
        if (*text != '\0') {
            ch = (uint8_t)*text++;
        }
        write_byte(ch, 1);
    }
}
