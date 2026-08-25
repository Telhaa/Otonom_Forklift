#ifndef ENKODER_H
#define ENKODER_H

#include "motor.h" /* MotorNo icin */
#include <stdint.h>

/* Iki encoder, PLL (Phase-Locked Loop) hiz kestirimi ile.
 *
 * MOT1: TIM3, PB4 = A (CH1), PB5  = B (CH2)
 * MOT2: TIM4, PB6 = CH1,    PB7  = CH2   (A/B caprazsa asagidaki YON duzeltir)
 * Her iki timer: Encoder Mode TI1 and TI2, Counter Period = 65535, filtre 10
 *
 * CPR = 6000 (100 PPR x 15:1 reduktor x 4; Tem 2026 kalibrasyonu)
 *
 * PLL, TIM7'nin 1 kHz kesmesinde kosar. CubeMX'te TIM7:
 *   Prescaler = 8399, Counter Period = 9, NVIC "TIM7 global interrupt" etkin */

#define ENCODER_CPR 6000U

/* Isaret duzeltme: Motor_Sur(m, +30) ile donerken hizi eksi cikan motorun
   carpanini -1 yapin (A/B rolleri fiziksel olarak ters demektir) */
#define ENK1_YON (-1)
#define ENK2_YON (-1)

/* --- PLL ayarlari --- */
#define PLL_FS_HZ                                                              \
  1000.0f /* TIM7 kesme frekansi (TIM7 ayariyla ayni olmali!)                  \
           */
#define PLL_BW_HZ                                                              \
  10.0f /* kucult -> puruzsuz/yavas, buyut -> hizli/gurultulu                  \
         */
#define PLL_ZETA 1.0f

void Enkoder_Init(void);
float Enkoder_TikS(MotorNo m);  /* teker hizi (tik/s); eksi = geri */
int32_t Enkoder_Aci(MotorNo m); /* 0-359 derece                    */
int32_t Enkoder_Tik(MotorNo m); /* acilistan beri ham kumulatif tik
                                   (isaretli, hic kirpilmaz)       */

#endif /* ENKODER_H */
