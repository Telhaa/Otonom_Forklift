#ifndef KOMUT_H
#define KOMUT_H

#include <stdint.h>

/* PC <-> STM32 ASCII test/debug haberlesmesi - SADECE USB CDC (micro-USB
 * CN5 -> PC'de /dev/ttyACM*).
 *
 * USART3 (PD8/PD9) artik Pi5'in binary ros2_control protokolune ayrildi
 * (bkz. pi_link.c/h) - ASCII komutlar oraya karisirsa Pi'nin COBS/R
 * cozumu bozulur. Takim pin plani: UART4 = bilgi ekrani, I2C3 = pusula.
 *
 * Komutlar '\n' ile biten ASCII satirlar:
 *   "ILERI\n" / "GERI\n"     -> iki motor sabit duty (PID kapanir)
 *   "DUR\n"                  -> hepsi durur (PID kapanir)
 *   "SUR <m1> <m2>\n"        -> isaretli duty, or. "SUR 50 -50"
 *   "HEDEF <rpm1> <rpm2>\n"  -> hiz modu: PID devreye girer
 *   "PID <kp_x100> <ki_x100>\n" -> kazanc ayari, or. "PID 40 300"
 * Her komuta "OK ..." / "HATA ..." cevabi doner.                          */

void Komut_Init(void);
void Komut_BaytAl(uint8_t b);   /* USB CDC alim kancasi:
                                   usbd_cdc_if.c -> CDC_Receive_FS icinden */
void Komut_Kontrol(void);       /* ana donguden surekli cagrilir */

#endif /* KOMUT_H */
