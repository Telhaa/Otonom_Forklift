#include "komut.h"
#include "motor.h"
#include "pid.h"
#include "stm32f4xx_hal.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

#define KOMUT_BUF_BOYU       24U
#define KOMUT_VARSAYILAN     80    /* ILERI/GERI duty yuzdesi */

static char     komut_buf[KOMUT_BUF_BOYU];
static uint8_t  komut_idx = 0;
static volatile uint8_t komut_hazir = 0;

/* printf ciktisini USB CDC'ye yonlendir (usdb-ttl donusturucu YOK,
   USART3 artik pi_link.c'nin binary hatti - buraya dokunulmaz) */
int _write(int file, char *ptr, int len)
{
  CDC_Transmit_FS((uint8_t *)ptr, (uint16_t)len);
  return len;
}

void Komut_Init(void)
{
  /* Alim USB CDC uzerinden kesmesiz calisir: usbd_cdc_if.c ->
     CDC_Receive_FS -> Komut_BaytAl() dogrudan cagrilir. */
}

/* Ortak satir ayristirici: usbd_cdc_if.c'deki CDC_Receive_FS'ten cagrilir */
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
    printf("OK ILERI\r\n");
  }
  else if (strcmp(komut_buf, "GERI") == 0) {
    Pid_Aktif(0);
    Motor_Sur(MOT1, -KOMUT_VARSAYILAN);
    Motor_Sur(MOT2, -KOMUT_VARSAYILAN);
    printf("OK GERI\r\n");
  }
  else if (strcmp(komut_buf, "DUR") == 0) {
    Pid_Aktif(0);
    Motor_HepsiDur();
    printf("OK DUR\r\n");
  }
  else if (sscanf(komut_buf, "SUR %d %d", &a, &b) == 2) {
    Pid_Aktif(0);                          /* duty modu: PID uyusun */
    a = sinirla(a);
    b = sinirla(b);
    Motor_Sur(MOT1, (int8_t)a);
    Motor_Sur(MOT2, (int8_t)b);
    printf("OK SUR %d %d\r\n", a, b);
  }
  else if (sscanf(komut_buf, "HEDEF %d %d", &a, &b) == 2) {
    Pid_Aktif(1);                          /* hiz modu: duty'yi PID bulur */
    Pid_Hedef(MOT1, (float)a);
    Pid_Hedef(MOT2, (float)b);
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
}


void Komut_Kontrol(void)
{
  if (komut_hazir) {
    komut_hazir = 0;
    Komut_Isle();
  }
}
