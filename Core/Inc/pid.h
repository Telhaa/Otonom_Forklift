#ifndef PID_H
#define PID_H

#include <stdint.h>
#include "motor.h"

/* Hiz PI kontrolcusu (motor basina bir tane, D terimi kullanilmiyor).
 *
 * TIM7'nin 1 kHz kesmesinde, PLL guncellemesinin hemen arkasinda kosar
 * (enkoder.c ISR sonunda Pid_Tik() cagirir).
 *
 *  * Pid_Aktif bir MOD SECICI DEGIL, emniyet mandalidir:
 *   Pid_Aktif(1) -> acilista bir kez (main.c). Kontrolci motorlari surebilir.
 *   Pid_Aktif(0) -> ariza/acil dur. Bir kez dustu mu, birinin BILEREK
 *                   geri acmasi gerekir (watchdog, enkoder arizasi, acil-dur).
 *
 * Kazanc birimleri: hata tik/s cinsinden, cikis duty (%) cinsinden.
 *
 * Kazanc degisiminde integral SIFIRLANIR (ayar sirasinda her deneme temiz
 * sayfadan kalksin diye). Bu, bilincli olarak bumpless davranistan vazgecmek
 * demektir - ayrintili gerekce pid.c'de Pid_Kazanc/Pid_Tik yorumlarinda.   */

void  Pid_Init(void);
void  Pid_Aktif(uint8_t aktif);            /* 0'a cekince integraller sifirlanir */
void  Pid_Hedef(MotorNo m, int32_t tik_s);
void  Pid_Kazanc( float kp, float ki);      /* iki motora ortak; ISR-guvenli,
                                              degisiklik varsa integrali sifirlar */
void  Pid_Tik(void);                       /* 1 kHz - SADECE enkoder ISR cagirir */
float Pid_SonCikis(MotorNo m);             /* son duty (telemetri/ayiklama icin) */

extern volatile uint8_t  pid_aktif;
extern volatile uint32_t son_cerceve_ms;   /* watchdog: son gecerli cerceve zamani */


typedef struct {
	float kp;
	float ki;
	uint8_t motor_id;
}motor_pi;

#endif /* PID_H */
