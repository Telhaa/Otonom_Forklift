#include "pid.h"
#include "enkoder.h"

#define PID_DT       0.001f    /* 1 kHz */
#define DUTY_SINIR   100.0f
#define RPM_SINIR    250.0f    /* motor etiketi 225: ustu fiziksel olarak anlamsiz */

/* Stiction on-beslemesi: knob testinde bulunan "kekeleme esigi" duty'sini
   buraya yazarsaniz PID dusuk hizda cok daha rahat eder (or. 6.0f).
   0 = kapali; once 0 ile ayarlayin, dusuk hiz sorunluysa acin.           */
#define TABAN_DUTY   0.0f

/* ROS2/rqt_reconfigure ile 60 RPM hedefinde ayarlandi (Tem 2026):
   iki motor da +-0.5 RPM icinde kararli durdu. Dusuk hizda (15 RPM)
   ayni kazanclarla titreme goruluyor - bu PID hatasi degil, motorun
   o hizdaki duty ihtiyacinin stiction/olu bolge sinirina yakin olmasi
   (bkz. TABAN_DUTY notu). Normal/yuksek hiz calismasi icin bu degerler
   gecerlidir. */
static float kp = 0.50f;   /* "PID <kp_x100> <ki_x100>" ile calisirken degisir */
static float ki = 2.30f;

static float hedef[MOTOR_SAYISI];
static float integral[MOTOR_SAYISI];    /* cikis (duty) biriminde */
static float son_cikis[MOTOR_SAYISI];
static volatile uint8_t pid_aktif = 0;

void Pid_Init(void)
{
  Pid_Aktif(0);
}

void Pid_Aktif(uint8_t aktif)
{
  if (!aktif) {
    for (int m = 0; m < (int)MOTOR_SAYISI; m++) {
      hedef[m]     = 0.0f;
      integral[m]  = 0.0f;
      son_cikis[m] = 0.0f;
    }
  }
  pid_aktif = aktif ? 1 : 0;
}

void Pid_Hedef(MotorNo m, float rpm)
{
  if (m >= MOTOR_SAYISI) return;
  if (rpm >  RPM_SINIR) rpm =  RPM_SINIR;
  if (rpm < -RPM_SINIR) rpm = -RPM_SINIR;
  hedef[m] = rpm;
}

void Pid_Kazanc(float yeni_kp, float yeni_ki)
{
  kp = yeni_kp;
  ki = yeni_ki;
  /* integral cikis biriminde tutuldugu icin sifirlamaya gerek yok:
     kazanc degisikligi calisirken zipla yaratmaz (bumpless) */
}

/* 1 kHz: enkoder ISR'sinin sonunda cagrilir */
void Pid_Tik(void)
{
  if (!pid_aktif) return;

  for (int m = 0; m < (int)MOTOR_SAYISI; m++)
  {
    float olcum = (float)Enkoder_RPMx100((MotorNo)m) / 100.0f;
    float e = hedef[m] - olcum;

    /* on besleme: hedefin yonunde sabit taban duty (stiction telafisi) */
    float ff = 0.0f;
    if      (hedef[m] >  0.5f) ff =  TABAN_DUTY;
    else if (hedef[m] < -0.5f) ff = -TABAN_DUTY;

    float yeni_integral = integral[m] + ki * e * PID_DT;
    float cikis = kp * e + yeni_integral + ff;

    /* anti-windup: cikis doymadiysa integrali guncelle, doyduysa dondur */
    if (cikis > DUTY_SINIR)       cikis = DUTY_SINIR;
    else if (cikis < -DUTY_SINIR) cikis = -DUTY_SINIR;
    else                          integral[m] = yeni_integral;

    /* hedef 0 = serbest durus: itmeyi kes, integrali bosalt */
    if (hedef[m] == 0.0f) {
      integral[m] = 0.0f;
      cikis = 0.0f;
    }

    son_cikis[m] = cikis;
    Motor_SurF((MotorNo)m, cikis);
  }
}

float Pid_SonCikis(MotorNo m)
{
  return (m < MOTOR_SAYISI) ? son_cikis[m] : 0.0f;
}
