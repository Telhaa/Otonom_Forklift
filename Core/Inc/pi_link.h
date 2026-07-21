#ifndef PI_LINK_H
#define PI_LINK_H

/* Raspberry Pi 5 <-> STM32 baglantisi - akka_ws/dc_motor_serial_hardware
 * ros2_control hardware plugin'i ile BIREBIR uyumlu binary protokol.
 *
 * Fiziksel: Pi5'in donanim UART'i (/dev/ttyAMA0, GPIO14=TX/pin8,
 * GPIO15=RX/pin10) DOGRUDAN USART3'e (PD8=TX, PD9=RX) kablolanir.
 * Ikisi de 3.3V mantik seviyesinde - USB-TTL donusturucu YOK, seviye
 * cevirici YOK: Pi TX -> STM32 RX (PD9), Pi RX -> STM32 TX (PD8),
 * GND ortak.
 *
 * Cerceveleme: COBS/R (cobsr.c/h), 0x00 bayti sinirlayici.
 * Bozulma kontrolu: CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF).
 *
 * Komut paketi (Pi5 -> STM32, COBS/R'dan once 10 ham bayt):
 *   float left_vel_cmd;   rad/s, MOT1 hedefi
 *   float right_vel_cmd;  rad/s, MOT2 hedefi
 *   uint16_t checksum;
 *
 * Geri besleme paketi (STM32 -> Pi5, COBS/R'dan once 18 ham bayt, ~50 Hz):
 *   float left_vel, right_vel;   rad/s, olculen
 *   float left_pos, right_pos;   rad
 *   uint16_t checksum;
 *
 * ONEMLI: USART3 artik SADECE bu ikili protokolu tasir. ILERI/SUR/HEDEF/
 * PID gibi ASCII komutlar artik yalnizca USB CDC uzerinden kabul edilir
 * (komut.c) - ikisi ayni hatta karisirsa Pi'nin COBS/R cozumu bozulur.
 *
 * Motor eslemesi: MOT1 = left_wheel_joint, MOT2 = right_wheel_joint
 * varsayildi. Robot ileri komutunda donup duz gitmiyorsa (donerek
 * ilerliyorsa) pi_link.c'deki Paket_Isle icinde MOT1/MOT2 atamasini
 * degistirin.
 *
 * Guvenlik: PI_LINK_ZAMANASIMI_MS suresince gecerli paket gelmezse
 * motorlar otomatik durur (Pi baglantisi koparsa robot kacmasin diye).  */

void Pi_Link_Init(void);
void Pi_Link_Guncelle(void);          /* ana donguden surekli cagrilir       */
void Pi_Link_TelemetriGonder(void);   /* ana donguden ~20ms'de bir cagrilir  */

#endif /* PI_LINK_H */
