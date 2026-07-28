#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* Cift motor, cift yon (BTS7960 x2, TIM1 20 kHz PWM)
 *
 * MOT1: R = TIM1_CH1 (PE9,  MOT1_R) , L = TIM1_CH2 (PE11, MOT1_L)
 * MOT2: R = TIM1_CH3 (PE13, MOT2_R) , L = TIM1_CH4 (PE14, MOT2_L)
 * Her iki surucunun R_EN + L_EN -> 3.3V                              */

typedef enum { MOT1 = 0, MOT2 = 1} MotorNo;
#define MOTOR_SAYISI				2

void Motor_Init(void);                    /* 4 PWM kanalini baslatir, durdurur   */
void Motor_Sur(MotorNo m, int8_t yuzde);  /* -100..+100 tam sayi (SUR komutu)    */
void Motor_SurF(MotorNo m, float yuzde);  /* ince cozunurluk (PID cikisi icin)   */
void Motor_Dur(MotorNo m);
void Motor_HepsiDur(void);

#endif /* MOTOR_H */
