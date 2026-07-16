#ifndef LCD_I2C_H
#define LCD_I2C_H

#include <stdint.h>

/* 16x2 HD44780 LCD, PCF8574 I2C sirt kartiyla.
 * Baglanti: SDA -> PB9, SCL -> PB6 (I2C1), VCC -> 5V
 * Adres 0x27; ekran tepki vermezse lcd_i2c.c icinde 0x3F yapin.  */

#define LCD_DERECE  ((char)0xDF)   /* HD44780 karakter setindeki ° isareti */

void lcd_init(void);
void lcd_goto(uint8_t satir, uint8_t sutun);   /* satir: 0-1, sutun: 0-15 */
void lcd_print(const char *s);
void lcd_cmd(uint8_t c);
void lcd_data(uint8_t d);

#endif /* LCD_I2C_H */
