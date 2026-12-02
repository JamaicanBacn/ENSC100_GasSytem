#ifndef LCD_H
#define LCD_H

// HD44780-compatible 16x2 character display, write-only 4-bit mode.
void lcd_init(void);
void lcd_write_line(unsigned row, const char *text);

#endif
