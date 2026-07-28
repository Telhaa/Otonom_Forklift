#include "komut.h"
#include "motor.h"
#include "pid.h"
#include "enkoder.h"
#include "stm32f4xx_hal.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

/* USB CDC ASCII komut katmani: satirlari ayristirir (HIZ/DUR/PID), PID
   hedefini kurar, VERI telemetrisini basar. Protokolun tamami komut.h'ta. */

#define KOMUT_BUF_BOYU       24U

static char     komut_buf[KOMUT_BUF_BOYU];
static uint8_t  komut_idx = 0;
static volatile uint8_t komut_hazir = 0;

/* printf ciktisini USB CDC'ye yonlendir */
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

static void Komut_Isle(void)
{
  int a, b;

  if (sscanf(komut_buf, "HIZ %d %d", &a, &b) == 2) {
    Pid_Aktif(1);                          /* hiz modu: duty'yi PID bulur */
    /* degerler rad/s x100 gelir: "HIZ 628 628" = 6.28 rad/s (~60 RPM) */
    Pid_Hedef(MOT1, (float)a / 100.0f);
    Pid_Hedef(MOT2, (float)b / 100.0f);
    printf("OK HIZ %d %d\r\n", a, b);
  }
  else if (strcmp(komut_buf, "DUR") == 0) { /* acil durus */
    Pid_Aktif(0);
    Motor_HepsiDur();
    printf("OK DUR\r\n");
  }
  else if (sscanf(komut_buf, "PID %d %d", &a, &b) == 2) {
    /* kazanclar 100 katiyla gelir: "PID 477 2196" -> kp=4.77, ki=21.96 */
    Pid_Kazanc((float)a / 100.0f, (float)b / 100.0f);
    printf("OK PID kp=%d.%02d ki=%d.%02d\r\n", a / 100, a % 100, b / 100, b % 100);
  }
  else {
    printf("HATA bilinmeyen komut: %s\r\n", komut_buf);
  }
}

/* Ana dongu 200 ms'de bir cagirir: acilistan beri ham kumulatif enkoder tigi.
   Hiz/aci HESAPLANMAZ - ROS tarafi tik farkindan kendi turetir (CPR=6000). */
void Komut_Telemetri(void)
{
  printf("VERI %ld %ld\r\n",
         (long)Enkoder_Pozisyon(MOT1), (long)Enkoder_Pozisyon(MOT2));
}

void Komut_Kontrol(void)
{
  if (komut_hazir) {
    komut_hazir = 0;
    Komut_Isle();
  }
}
