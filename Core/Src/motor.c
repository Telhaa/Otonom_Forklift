#include "motor.h"
#include "stm32f4xx_hal.h"

extern TIM_HandleTypeDef htim1;   /* CubeMX main.c'de tanimli */

/* Kanal eslemesi (motor.h'taki tabloya gore) */
static const uint32_t kanal_R[MOTOR_SAYISI] = { TIM_CHANNEL_1, TIM_CHANNEL_3 };
static const uint32_t kanal_L[MOTOR_SAYISI] = { TIM_CHANNEL_2, TIM_CHANNEL_4 };

/* Montaj/kablolama yonu duzeltme: ayni komutta iki motor FIZIKSEL olarak
   ayni yone donmuyorsa ters donenin carpanini -1 yapin.
   (MOT2'nin surucu kablolamasi ayna oldugu icin -1; boylece
    Motor_Sur(m, +50) = iki motorda da ayni yon = artı RPM okumasi) */
static const int32_t motor_yon[MOTOR_SAYISI] = { +1, -1 };

void Motor_Init(void)
{
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  Motor_HepsiDur();
}

/* Ince cozunurluklu surme: PID gibi surekli cikislar icin.
   Motor_Sur'un %1'lik adimlari kontrolcuyu titretir; burada duty
   dogrudan float'tan CCR'a cevrilir (8400 adim cozunurluk).       */
void Motor_SurF(MotorNo m, float yuzde)
{
  if (m >= MOTOR_SAYISI) return;

  float d = yuzde * (float)motor_yon[m];
  if (d >  100.0f) d =  100.0f;
  if (d < -100.0f) d = -100.0f;

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
  float mag = (d < 0.0f) ? -d : d;
  uint32_t ccr = (uint32_t)(mag * (float)(arr + 1U) / 100.0f);

  /* ONCE pasif taraf sifirlanir: iki girisin ayni anda aktif oldugu
     bir an bile olmamali (BTS7960 kisa devre riski) */
  if (d >= 0.0f) {                                    /* ileri (CW)  */
    __HAL_TIM_SET_COMPARE(&htim1, kanal_L[m], 0);
    __HAL_TIM_SET_COMPARE(&htim1, kanal_R[m], ccr);
  } else {                                            /* geri (CCW)  */
    __HAL_TIM_SET_COMPARE(&htim1, kanal_R[m], 0);
    __HAL_TIM_SET_COMPARE(&htim1, kanal_L[m], ccr);
  }
}

void Motor_Sur(MotorNo m, int8_t yuzde)
{
  Motor_SurF(m, (float)yuzde);
}

void Motor_Dur(MotorNo m)
{
  Motor_Sur(m, 0);
}

void Motor_HepsiDur(void)
{
  Motor_Dur(MOT1);
  Motor_Dur(MOT2);
}
