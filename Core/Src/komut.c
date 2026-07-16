#include "komut.h"
#include "motor.h"
#include "pid.h"
#include "stm32f4xx_hal.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart3;   /* yedek kanal: USART3, PD8=TX PD9=RX */

#define KOMUT_BUF_BOYU       24U
#define KOMUT_VARSAYILAN     80    /* ILERI/GERI duty yuzdesi                     */
#define KOMUT_ZAMANASIMI_MS  0U    /* 0 = kapali. ROS2 surekli kontrole gecince   */
                                   /* 500 yapin (kopru periyodik komut yollamali) */

static uint8_t  rx_byte;                    /* USART3 kesme bayti */
static char     komut_buf[KOMUT_BUF_BOYU];
static uint8_t  komut_idx = 0;
static volatile uint8_t komut_hazir = 0;
static uint32_t son_komut_ms = 0;
static uint8_t  motor_aktif  = 0;

/* printf -> iki kanala birden: USB CDC (bagliysa) + USART3 */
int _write(int file, char *ptr, int len)
{
  CDC_Transmit_FS((uint8_t *)ptr, (uint16_t)len);   /* USB yoksa sessizce gecer */
  HAL_UART_Transmit(&huart3, (uint8_t *)ptr, len, HAL_MAX_DELAY);
  return len;
}

void Komut_Init(void)
{
  son_komut_ms = HAL_GetTick();
  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}

/* Ortak satir ayristirici: bayt USB'den de USART3'ten de gelebilir */
void Komut_BaytAl(uint8_t b)
{
  char c = (char)b;
  if (c == '\n' || c == '\r') {
    if (komut_idx > 0) {                     /* bos satirlari yok say */
      komut_buf[komut_idx] = '\0';
      komut_hazir = 1;
      komut_idx = 0;
    }
  } else if (komut_idx < KOMUT_BUF_BOYU - 1U) {
    komut_buf[komut_idx++] = c;
  } else {
    komut_idx = 0;                           /* tasan satiri at */
  }
}

/* USART3 kanali: her baytta kesme, bayt ortak ayristiriciya gider */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) {
    Komut_BaytAl(rx_byte);
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}

static int32_t sinirla(int32_t d)
{
  if (d >  100) return  100;
  if (d < -100) return -100;
  return d;
}

static void Komut_Isle(void)
{
  int a, b;

  if (strcmp(komut_buf, "ILERI") == 0) {
    Pid_Aktif(0);                          /* duty modu: PID uyusun */
    Motor_Sur(MOT1, +KOMUT_VARSAYILAN);
    Motor_Sur(MOT2, +KOMUT_VARSAYILAN);
    motor_aktif = 1;
    printf("OK ILERI\r\n");
  }
  else if (strcmp(komut_buf, "GERI") == 0) {
    Pid_Aktif(0);
    Motor_Sur(MOT1, -KOMUT_VARSAYILAN);
    Motor_Sur(MOT2, -KOMUT_VARSAYILAN);
    motor_aktif = 1;
    printf("OK GERI\r\n");
  }
  else if (strcmp(komut_buf, "DUR") == 0) {
    Pid_Aktif(0);
    Motor_HepsiDur();
    motor_aktif = 0;
    printf("OK DUR\r\n");
  }
  else if (sscanf(komut_buf, "SUR %d %d", &a, &b) == 2) {
    Pid_Aktif(0);                          /* duty modu: PID uyusun */
    a = sinirla(a);
    b = sinirla(b);
    Motor_Sur(MOT1, (int8_t)a);
    Motor_Sur(MOT2, (int8_t)b);
    motor_aktif = (a != 0 || b != 0);
    printf("OK SUR %d %d\r\n", a, b);
  }
  else if (sscanf(komut_buf, "HEDEF %d %d", &a, &b) == 2) {
    Pid_Aktif(1);                          /* hiz modu: duty'yi PID bulur */
    Pid_Hedef(MOT1, (float)a);
    Pid_Hedef(MOT2, (float)b);
    motor_aktif = (a != 0 || b != 0);
    printf("OK HEDEF %d %d\r\n", a, b);
  }
  else if (sscanf(komut_buf, "PID %d %d", &a, &b) == 2) {
    /* kazanclar 100 katiyla gelir: "PID 40 300" -> kp=0.40, ki=3.00 */
    Pid_Kazanc((float)a / 100.0f, (float)b / 100.0f);
    printf("OK PID kp=%d.%02d ki=%d.%02d\r\n", a / 100, a % 100, b / 100, b % 100);
  }
  else {
    printf("HATA bilinmeyen komut: %s\r\n", komut_buf);
  }

  son_komut_ms = HAL_GetTick();
}

void Komut_Kontrol(void)
{
  if (komut_hazir) {
    komut_hazir = 0;
    Komut_Isle();
  }

  /* sigorta: USART3 RX kesmesi dustuyse yeniden kur */
  if (huart3.RxState == HAL_UART_STATE_READY)
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);

#if KOMUT_ZAMANASIMI_MS > 0
  if (motor_aktif && (HAL_GetTick() - son_komut_ms > KOMUT_ZAMANASIMI_MS)) {
    Motor_HepsiDur();
    Pid_Aktif(0);
    motor_aktif = 0;
    printf("ZAMANASIMI: motorlar durduruldu\r\n");
  }
#endif
}
