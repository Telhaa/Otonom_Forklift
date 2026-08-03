#include "pid.h"
#include "enkoder.h"
#include "main.h"       /* HAL_GetTick icin */

#define PID_DT       0.001f    /* 1 kHz */
#define DUTY_SINIR   200.0f
#define TIKS_SINIR   25000.0f  /* 25000 tik/s = 250 RPM; motor etiketi 225 RPM,
                                  ustu fiziksel olarak anlamsiz (1 RPM = 100 tik/s) */

// Motorun pürüssüz calışabileceği alt sınırı kaydet testten sonra
#define TABAN_DUTY   15.0f

#define WATCHDOG_MS  3000U       /* bu sure boyunca gecerli cerceve gelmezse dur */

/* cerceve ile canli degisir */
/*PI degerleri kp ve ki*/
static float kp = 0.0035f;
static float ki = 0.007f;

static int32_t hedef[MOTOR_SAYISI];
static float integral[MOTOR_SAYISI];    /* cikis (duty) biriminde */
static float son_cikis[MOTOR_SAYISI];
volatile uint8_t  pid_aktif = 0;
volatile uint32_t son_cerceve_ms = 0;   /* watchdog: son gecerli cerceve zamani */


static volatile float   bekleyen_kp, bekleyen_ki;
static volatile uint8_t kazanc_bekliyor = 0;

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
    Motor_HepsiDur();
  } else {
    son_cerceve_ms = HAL_GetTick();
  }
  pid_aktif = aktif ? 1 : 0;
}

void Pid_Hedef(MotorNo m, int32_t tik_s)
{
  if (m >= MOTOR_SAYISI) return;
//  if (tik_s >  TIKS_SINIR) tik_s =  TIKS_SINIR;
//  if (tik_s < -TIKS_SINIR) tik_s = -TIKS_SINIR;
  hedef[m] = tik_s;

}

void Pid_Kazanc(float yeni_kp, float yeni_ki)
{
  /* !(x >= 0) yazimi NaN'i da yakalar: NaN ile her karsilastirma false'tur */
  if (!(yeni_kp >= 0.0f) || !(yeni_ki >= 0.0f))   return;  /* NaN / negatif  */
  if (yeni_kp > 1.0f     || yeni_ki > 1.0f)       return;  /* sacma buyuk    */

  /* "bos cerceve" (0/0) sentinel'i kaldirildi - artik cagiran taraf
     (serial.c) frame.pid_settings.has_changed'e bakip sadece gercekten
     degisiklik varken cagiriyor, o yuzden kp=0/ki=0'i da gecerli bir
     istek olarak kabul edebiliriz. */
  if (yeni_kp == kp && yeni_ki == ki) return;              /* degisiklik yok */

  bekleyen_kp = yeni_kp;
  bekleyen_ki = yeni_ki;
  kazanc_bekliyor = 1;
}

/* 1 kHz: enkoder ISR'sinin sonunda cagrilir.
   Akis: olc -> hata -> PI + on-besleme -> doyma/anti-windup -> motora yaz */
void Pid_Tik(void)
{

  if (kazanc_bekliyor) {
    kp = bekleyen_kp;
    ki = bekleyen_ki;
    for (int m = 0; m < (int)MOTOR_SAYISI; m++) integral[m] = 0.0f;
    kazanc_bekliyor = 0;
  }

//  if (pid_aktif && (HAL_GetTick() - son_cerceve_ms > WATCHDOG_MS)) {
//    Pid_Aktif(0);
//  }
//
  if (!pid_aktif) return;

  for (int m = 0; m < (int)MOTOR_SAYISI; m++)
  {

	    float olcum = Enkoder_TikS((MotorNo)m);
	    float e = hedef[m] - olcum;		// e = hata farkı (hedef - olcum)


	    float ff = 0.0f;
	    if      (hedef[m] >  50.0f) ff =  TABAN_DUTY; // eger 50 tik altındaysa motorlar donmez
	    else if (hedef[m] < -50.0f) ff = -TABAN_DUTY;


    float yeni_integral = integral[m] + ki * e * PID_DT;  // değerleri değiştirdikten sonra integrali de tekrardan ekle
    float cikis = kp * e + yeni_integral + ff;  // duty olarak gönderilen veri

    // %100 doluluktan fazla gelirse sapıtma yapmasın diye alınmış önlem
    if (cikis > DUTY_SINIR)       cikis = DUTY_SINIR;
    else if (cikis < -DUTY_SINIR) cikis = -DUTY_SINIR;
    else                          integral[m] = yeni_integral;

    // hareket bitince cıkısı ve integrali sıfırla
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
  return son_cikis[m];
}
