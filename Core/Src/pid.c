#include "pid.h"
#include "enkoder.h"
#include "main.h"       /* HAL_GetTick icin */

#define PID_DT       0.001f    /* 1 kHz */
#define DUTY_SINIR   100.0f
#define TIKS_SINIR   25000.0f  /* 25000 tik/s = 250 RPM; motor etiketi 225 RPM,
                                  ustu fiziksel olarak anlamsiz (1 RPM = 100 tik/s) */

/* Stiction on-beslemesi: knob testinde bulunan "kekeleme esigi" duty'sini
   buraya yazarsaniz PID dusuk hizda cok daha rahat eder (or. 6.0f).
   0 = kapali; once 0 ile ayarlayin, dusuk hiz sorunluysa acin.           */
#define TABAN_DUTY   0.0f

#define WATCHDOG_MS  3000U       /* bu sure boyunca gecerli cerceve gelmezse dur */

/* 6000 tik/s (60 RPM) hedefinde ayarlandi (Tem 2026): iki motor da +-50 tik/s
   icinde kararli durdu. Dusuk hizda (1500 tik/s) ayni kazanclarla titreme
   goruluyor - bu PID hatasi degil, motorun o hizdaki duty ihtiyacinin
   stiction/olu bolge sinirina yakin olmasi (bkz. TABAN_DUTY notu).

   Birim tarihcesi: RPM doneminde kp=0.50, ki=2.30 idi. 1 RPM = 6000/60 =
   tam 100 tik/s oldugu icin ayni duty tepkisi 100'e bolunerek elde edilir.
   (Arada rad/s donemi de yasandi: kp=4.77, ki=21.96.)
   Dogrulama: motor dururken hedef 6000 tik/s -> P terimi = 0.005*6000 = %30
   duty; rad/s ile 4.77*6.28 = %29.96. Ayni ayar, farkli kilik.            */
static float kp = 0.005f;   /* cerceve ile canli degisir */
static float ki = 0.023f;


static float hedef[MOTOR_SAYISI];
static float integral[MOTOR_SAYISI];    /* cikis (duty) biriminde */
static float son_cikis[MOTOR_SAYISI];
volatile uint8_t  pid_aktif = 0;
volatile uint32_t son_cerceve_ms = 0;   /* watchdog: son gecerli cerceve zamani */

/* Bekleyen kazanc degisikligi. Pid_Kazanc UART kesmesinden cagrildigi icin
   kp/ki'ye ve integrale ORADA dokunulmaz; sadece istek birakilir, uygulamayi
   Pid_Tik kendi guvenli aninda yapar (gerekcesi Pid_Kazanc yorumunda). */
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
  if (tik_s >  TIKS_SINIR) tik_s =  TIKS_SINIR;
  if (tik_s < -TIKS_SINIR) tik_s = -TIKS_SINIR;
  hedef[m] = tik_s;

}

/* UART kesmesinden cagrilir (serial.c, her cerceve). Kendisi hicbir seyi
   degistirmez: gecerli ve GERCEKTEN YENI bir kazanc ciftini istek olarak
   birakir, uygulamayi Pid_Tik yapar.

   Iki nokta kritik:
   1) Degisiklik testi ZORUNLU. rx_frame periyodik bir DURUM cercevesi -
      ayni kazanclar saniyede onlarca kez gelir. Testi kaldirirsan integral
      her cercevede sifirlanir, hicbir zaman dolamaz ve kontrolci sessizce
      saf P'ye duser.
   2) Uygulama neden burada degil? Bu ISR, Pid_Tik'i tam ortasindan bolebilir;
      integral[m] = 0 yazsak bir sonraki satirda eski deger uzerine yazilip
      sifirlama kaybolabilir - ve kazanclar artik "ayni" oldugu icin bir daha
      denenmez. Bayrak ile Pid_Tik'e devrederek bu yarisi tumden kaldiriyoruz.

   Float'ta == burada dogru: matematiksel yakinlik degil, "telden gelen bit
   deseni sakladigimdan farkli mi" kimlik testi yapiyoruz.                  */
void Pid_Kazanc(float yeni_kp, float yeni_ki)
{
  /* !(x >= 0) yazimi NaN'i da yakalar: NaN ile her karsilastirma false'tur */
  if (!(yeni_kp >= 0.0f) || !(yeni_ki >= 0.0f))   return;  /* NaN / negatif  */
  if (yeni_kp > 1.0f     || yeni_ki > 1.0f)       return;  /* sacma buyuk    */
  if (yeni_kp == 0.0f    && yeni_ki == 0.0f)      return;  /* bos cerceve    */

  if (yeni_kp == kp && yeni_ki == ki) return;              /* degisiklik yok */

  bekleyen_kp = yeni_kp;
  bekleyen_ki = yeni_ki;
  kazanc_bekliyor = 1;
}

/* 1 kHz: enkoder ISR'sinin sonunda cagrilir.
   Akis: olc -> hata -> PI + on-besleme -> doyma/anti-windup -> motora yaz */
void Pid_Tik(void)
{
  /* Bekleyen kazanc varsa once onu uygula. Bu blok 1 kHz'de degil, SADECE
     ROS yeni bir ayar gonderdiginde bir kez calisir (bayrak hemen duser).
     kp ve ki birlikte yazilir -> "yeni kp + eski ki" karisimi olusmaz.

     Integral neden sifirlaniyor? Eski kazanclarla birikmis integral yeni
     kazanclarin etkisini maskeler; ayar sirasinda her deneme ayni durumdan
     kalksin diye temiz sayfa aciyoruz. BEDELI: bumpless ozelligi kaybolur -
     yuk altinda calisirken kazanc degistirirsen integralin tuttugu kararli
     duty aniden sifirlanir ve hiz ~1/ki saniye (≈45 ms) boyunca cukur yapar.
     Ayar asamasi icin dogru secim; sahaya cikarken gozden gecirilmeli.      */
  if (kazanc_bekliyor) {
    kp = bekleyen_kp;
    ki = bekleyen_ki;
    for (int m = 0; m < (int)MOTOR_SAYISI; m++) integral[m] = 0.0f;
    kazanc_bekliyor = 0;
  }

  if (pid_aktif && (HAL_GetTick() - son_cerceve_ms > WATCHDOG_MS)) {
    Pid_Aktif(0);
  }

  if (!pid_aktif) return;

  for (int m = 0; m < (int)MOTOR_SAYISI; m++)
  {
	    /* 1) hata (tik/s): hedef hiz ile PLL'den okunan gercek hiz farki */
	    float olcum = Enkoder_TikS((MotorNo)m);
	    float e = hedef[m] - olcum;

	    /* 2) stiction on-beslemesi: hedef sifir degilse (esik 50 tik/s = 0.5 RPM)
	          hedefin yonunde sabit TABAN_DUTY eklenir */
	    float ff = 0.0f;
	    if      (hedef[m] >  50.0f) ff =  TABAN_DUTY;
	    else if (hedef[m] < -50.0f) ff = -TABAN_DUTY;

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
