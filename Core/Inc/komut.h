#ifndef KOMUT_H
#define KOMUT_H

#include <stdint.h>

/* PC <-> STM32 ASCII haberlesmesi - SADECE USB CDC (micro-USB
 * CN5 -> PC'de /dev/ttyACM*).
 *
 * Komutlar '\n' ile biten ASCII satirlar (hiz rad/s x100 tam sayi):
 *   "HIZ <w1_x100> <w2_x100>\n" -> hiz modu, rad/s x100
 *                                  (or. "HIZ 628 628" = 6.28 rad/s ~ 60 RPM)
 *   "DUR\n"            -> acil durus (PID kapanir, motorlar durur)
 *   "PID <kp_x100> <ki_x100>\n" -> kazanc ayari, or. "PID 477 2196"
 * Her komuta "OK ..." / "HATA ..." cevabi doner.
 *
 * Telemetri (ana dongu, 200 ms'de bir):
 *   "VERI <tik1> <tik2>" -> acilistan beri ham kumulatif enkoder tigi
 *     (int32, isaretli, hic sifirlanmaz/kirpilmaz; 6000 tik = 1 teker turu).
 *     Hiz/aci firmware'de HESAPLANMAZ - ROS tarafi tik farkindan turetir.
 *     Tasma: +-2^31 tik ~ +-357 bin tur; pratikte sorun degil.
 *             */

void Komut_Init(void);
void Komut_BaytAl(uint8_t b);   /* USB CDC alim kancasi:
                                   usbd_cdc_if.c -> CDC_Receive_FS icinden */
void Komut_Kontrol(void);       /* ana donguden surekli cagrilir */
void Komut_Telemetri(void);     /* VERI satirini basar (hiz mm/s, yol mm) */

#endif /* KOMUT_H */
