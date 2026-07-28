#include "pid.h"
#include "enkoder.h"

#define PID_DT       0.001f    /* 1 kHz */
#define DUTY_SINIR   100.0f
#define RADS_SINIR   26.2f     /* motor etiketi 225 RPM = 23.6 rad/s: ustu fiziksel olarak anlamsiz */

/* Stiction on-beslemesi: knob testinde bulunan "kekeleme esigi" duty'sini
   buraya yazarsaniz PID dusuk hizda cok daha rahat eder (or. 6.0f).
   0 = kapali; once 0 ile ayarlayin, dusuk hiz sorunluysa acin.           */
#define TABAN_DUTY   0.0f

/* ROS2/rqt_reconfigure ile 6.28 rad/s (60 RPM) hedefinde ayarlandi (Tem 2026):
   iki motor da +-0.05 rad/s icinde kararli durdu. Dusuk hizda (1.6 rad/s)
   ayni kazanclarla titreme goruluyor - bu PID hatasi degil, motorun
   o hizdaki duty ihtiyacinin stiction/olu bolge sinirina yakin olmasi
   (bkz. TABAN_DUTY notu). Normal/yuksek hiz calismasi icin bu degerler
   gecerlidir.
   Not: RPM doneminde kp=0.50, ki=2.30 idi; hata birimi rad/s olunca ayni
   duty tepkisi icin kazanclar 60/(2*pi) = 9.5493 ile carpildi. */
static float kp = 4.77f;   /* "PID <kp_x100> <ki_x100>" ile calisirken degisir */
static float ki = 21.96f;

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

void Pid_Hedef(MotorNo m, float rad_s)
{
  if (m >= MOTOR_SAYISI) return;
  if (rad_s >  RADS_SINIR) rad_s =  RADS_SINIR;
  if (rad_s < -RADS_SINIR) rad_s = -RADS_SINIR;
  hedef[m] = rad_s;
}

void Pid_Kazanc(float yeni_kp, float yeni_ki)
{
	if(yeni_kp == kp) return;
	if(yeni_ki == ki) return;

  kp = yeni_kp;
  ki = yeni_ki;
  /* integral cikis biriminde tutuldugu icin sifirlamaya gerek yok:
     kazanc degisikligi calisirken zipla yaratmaz (bumpless) */
}

/* 1 kHz: enkoder ISR'sinin sonunda cagrilir.
   Akis: olc -> hata -> PI + on-besleme -> doyma/anti-windup -> motora yaz */
void Pid_Tik(void)
{
  if (!pid_aktif) return;

  for (int m = 0; m < (int)MOTOR_SAYISI; m++)
  {
    /* 1) hata (rad/s): hedef hiz ile PLL'den okunan gercek hiz farki */
    float olcum = Enkoder_RadS((MotorNo)m);
    float e = hedef[m] - olcum;

    /* 2) stiction on-beslemesi: hedef sifir degilse (esik 0.05 rad/s)
          hedefin yonunde sabit TABAN_DUTY eklenir */
    float ff = 0.0f;
    if      (hedef[m] >  0.05f) ff =  TABAN_DUTY;
    else if (hedef[m] < -0.05f) ff = -TABAN_DUTY;

    /* 3) PI cikisi (duty %) - integral once adaya yazilir, adim 4 karar verir */
    float yeni_integral = integral[m] + ki * e * PID_DT;
    float cikis = kp * e + yeni_integral + ff;

    /* 4) doyma + anti-windup: cikis +-100'e dayandiysa integral BUYUTULMEZ.
          Yoksa motor verebileceginden fazlasi integralde birikir ve doyma
          bitince buyuk bir asma/gecikme (windup) yasanir. */
    if (cikis > DUTY_SINIR)       cikis = DUTY_SINIR;
    else if (cikis < -DUTY_SINIR) cikis = -DUTY_SINIR;
    else                          integral[m] = yeni_integral;

    /* 5) hedef tam 0 = dur istegi: integrali de bosalt ki tekrar
          kalkista eski birikim ani firlama yaptirmasin */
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
