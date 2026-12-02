#ifndef LCD_H
#define LCD_H
#include "esp_err.h"

// HD44780-compatible 16x2, write-only 4-bit interface.
// Success indicates GPIO configuration, not an LCD acknowledgement.
esp_err_t lcd_init(void);
void lcd_write_line(unsigned row, const char *text);
#endif
