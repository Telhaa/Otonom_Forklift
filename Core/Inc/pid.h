#ifndef PID_H
#define PID_H

#include <stdint.h>
#include "motor.h"

/* Hiz PI kontrolcusu (motor basina bir tane, D terimi kullanilmiyor).
 *
 * TIM7'nin 1 kHz kesmesinde, PLL guncellemesinin hemen arkasinda kosar
 * (enkoder.c ISR sonunda Pid_Tik() cagirir).
 *
 * Iki mod:
 *   Pid_Aktif(0) -> duty modu: SUR komutu motoru dogrudan surer (PID uyur)
 *   Pid_Aktif(1) -> hiz modu : hedef rad/s verilir, duty'yi PID bulur
 *
 * Kazanc birimleri: hata rad/s cinsinden, cikis duty (%) cinsinden.
 * Integral, cikis biriminde tutulur (ki degisince zipla olmaz).           */

void  Pid_Init(void);
void  Pid_Aktif(uint8_t aktif);            /* 0'a cekince integraller sifirlanir */
void  Pid_Hedef(MotorNo m, float rad_s);
void  Pid_Kazanc(float kp, float ki);      /* iki motora ortak */
void  Pid_Tik(void);                       /* 1 kHz - SADECE enkoder ISR cagirir */
float Pid_SonCikis(MotorNo m);             /* son duty (telemetri/ayiklama icin) */

#endif /* PID_H */
