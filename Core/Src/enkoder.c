#include "enkoder.h"
#include "pid.h"
#include "stm32f4xx_hal.h"

extern TIM_HandleTypeDef htim3;   /* MOT1 encoder sayaci  */
extern TIM_HandleTypeDef htim4;   /* MOT2 encoder sayaci  */
extern TIM_HandleTypeDef htim7;   /* 1 kHz PLL kesmesi    */

typedef struct {
  TIM_HandleTypeDef *htim;
  int32_t            yon;        /* +1 / -1 isaret duzeltme            */
  uint16_t           enc_prev;
  volatile int32_t   pos_total;  /* toplam pozisyon (sayim)            */
  volatile float     theta;      /* PLL tahmini pozisyon (sayim)       */
  volatile float     omega;      /* PLL tahmini hiz (sayim/s)          */
} EnkoderDurum;

static EnkoderDurum enk[MOTOR_SAYISI];
static float   pll_kp, pll_ki;
static int32_t pos_rebase;

void Enkoder_Init(void)
{
  enk[MOT1].htim = &htim3;  enk[MOT1].yon = ENK1_YON;
  enk[MOT2].htim = &htim4;  enk[MOT2].yon = ENK2_YON;

  /* PLL kazanclari: Kp = 2*zeta*wn, Ki = wn^2 */
  const float wn = 2.0f * 3.14159265f * PLL_BW_HZ;
  pll_kp = 2.0f * PLL_ZETA * wn;
  pll_ki = wn * wn;

  /* float hassasiyet korumasi esigi (CPR'nin tam kati) */
  pos_rebase = (1000000L / (int32_t)ENCODER_CPR) * (int32_t)ENCODER_CPR;

  for (int i = 0; i < (int)MOTOR_SAYISI; i++) {
    enk[i].enc_prev  = 0;
    enk[i].pos_total = 0;
    enk[i].theta     = 0.0f;
    enk[i].omega     = 0.0f;
    HAL_TIM_Encoder_Start(enk[i].htim, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(enk[i].htim, 0);
  }

  HAL_TIM_Base_Start_IT(&htim7);   /* PLL kesmesini baslat */
}

/* ==================== PLL cekirdegi: TIM7 kesmesi, 1 kHz ====================
 * Her iki encoder icin: pozisyon farki okunur, PLL tahmini pozisyonunu
 * gercege kilitler; kilitliyken omega = suzulmus gercek hiz (sayim/s).     */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
    const float dt = 1.0f / PLL_FS_HZ;

    for (int i = 0; i < (int)MOTOR_SAYISI; i++)
    {
      EnkoderDurum *e = &enk[i];

      uint16_t now = __HAL_TIM_GET_COUNTER(e->htim);
      int16_t  d   = (int16_t)(now - e->enc_prev);   /* sarma-guvenli */
      e->enc_prev = now;
      e->pos_total += (int32_t)d * e->yon;

      float hata = (float)e->pos_total - e->theta;
      e->omega += pll_ki * hata * dt;
      e->theta += (e->omega + pll_kp * hata) * dt;

      if (e->pos_total >  pos_rebase) { e->pos_total -= pos_rebase; e->theta -= (float)pos_rebase; }
      if (e->pos_total < -pos_rebase) { e->pos_total += pos_rebase; e->theta += (float)pos_rebase; }
    }

    Pid_Tik();   /* hiz olcumu tazelendi -> kontrolcu ayni tikta kossun */
  }
}

int32_t Enkoder_RPMx100(MotorNo m)
{
  if (m >= MOTOR_SAYISI) return 0;
  /* rpm = omega(sayim/s) * 60 / CPR ; x100 icin carpan 6000 */
  return (int32_t)(enk[m].omega * 6000.0f / (float)ENCODER_CPR);
}

int32_t Enkoder_RPM(MotorNo m)
{
  return Enkoder_RPMx100(m) / 100;
}

int32_t Enkoder_Aci(MotorNo m)
{
  if (m >= MOTOR_SAYISI) return 0;
  int32_t pos = enk[m].pos_total;          /* volatile'i bir kez oku */
  int32_t cpr = (int32_t)ENCODER_CPR;
  return (((pos % cpr) + cpr) % cpr) * 360 / cpr;
}

int32_t Enkoder_Pozisyon(MotorNo m)
{
  if (m >= MOTOR_SAYISI) return 0;
  return enk[m].pos_total;
}
