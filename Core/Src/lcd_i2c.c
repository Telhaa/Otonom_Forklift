#include "lcd_i2c.h"
#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef hi2c1;

#define LCD_ADDR  (0x27 << 1)

static void lcd_send(uint8_t byte, uint8_t rs)
{
  uint8_t u  = byte & 0xF0;          /* ust nibble */
  uint8_t l  = (byte << 4) & 0xF0;   /* alt nibble */
  uint8_t bl = 0x08;                 /* arka isik acik */
  uint8_t t[4] = {
    u | bl | rs | 0x04,              /* EN = 1 */
    u | bl | rs,                     /* EN = 0 -> veri kilitlenir */
    l | bl | rs | 0x04,
    l | bl | rs
  };
  HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, t, 4, 100);
  HAL_Delay(1);
}

void lcd_cmd(uint8_t c)  { lcd_send(c, 0x00); }
void lcd_data(uint8_t d) { lcd_send(d, 0x01); }

void lcd_init(void)
{
  HAL_Delay(50);      /* LCD'nin acilista toparlanma suresi */
  lcd_cmd(0x33);
  lcd_cmd(0x32);      /* 4-bit moda gecis */
  lcd_cmd(0x28);      /* 2 satir, 5x8 font */
  lcd_cmd(0x0C);      /* ekran acik, imlec kapali */
  lcd_cmd(0x06);      /* yazi saga dogru ilerlesin */
  lcd_cmd(0x01);      /* ekrani temizle */
  HAL_Delay(2);
}

void lcd_goto(uint8_t satir, uint8_t sutun)
{
  lcd_cmd((satir == 0 ? 0x80 : 0xC0) + sutun);
}

void lcd_print(const char *s)
{
  while (*s) lcd_data((uint8_t)*s++);
}
