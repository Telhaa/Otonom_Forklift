#include "pi_link.h"
#include "cobsr.h"
#include "motor.h"
#include "pid.h"
#include "enkoder.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart3;   /* Pi5 hatti: PD8=TX, PD9=RX (CubeMX main.c) */

#define PI_LINK_ZAMANASIMI_MS  300U   /* bu sure gecerli paket gelmezse motor durur */

#define PI_F         3.14159265358979323846f
#define RPM_TO_RADS  (2.0f * PI_F / 60.0f)
#define RADS_TO_RPM  (60.0f / (2.0f * PI_F))
#define TICK_TO_RAD  (2.0f * PI_F / (float)ENCODER_CPR)

#pragma pack(push, 1)
typedef struct {
  float    left_vel_cmd;    /* rad/s */
  float    right_vel_cmd;   /* rad/s */
  uint16_t checksum;
} KomutPaketi;               /* Pi5 -> STM32, 10 bayt ham */

typedef struct {
  float    left_vel;        /* rad/s */
  float    right_vel;       /* rad/s */
  float    left_pos;        /* rad */
  float    right_pos;       /* rad */
  uint16_t checksum;
} GeriBesleme;                /* STM32 -> Pi5, 18 bayt ham */
#pragma pack(pop)

static uint8_t  rx_byte;                /* kesmede alinan tek bayt (COBS/R kodlu) */
static uint8_t  rx_buf[48];             /* biriken kodlu cerceve                  */
static uint8_t  rx_idx = 0;
static volatile uint8_t paket_hazir = 0;
static uint8_t  paket_kopya[48];
static uint8_t  paket_uzunluk = 0;

static uint32_t son_paket_ms = 0;
static uint8_t  pi_aktif = 0;   /* 1 = Pi'den en az bir gecerli paket geldi */

/* ---- Teshis sayaclari: USB CDC uzerinden "USART3'te gercekten ne oluyor"
   sorusuna cevap vermek icin. printf CDC'ye gider, USART3'e karismaz. ---- */
static volatile uint32_t sayac_bayt          = 0;  /* USART3'te alinan HER bayt   */
static uint32_t          sayac_paket_gecerli = 0;  /* CRC'si tutan komut paketi   */
static uint32_t          sayac_paket_hata    = 0;  /* decode/boyut/CRC hatasi     */
static float              son_left_cmd = 0.0f, son_right_cmd = 0.0f;
static uint32_t          son_rapor_ms = 0;

/* CRC16-CCITT-FALSE: dc_motor_serial_hardware/motor_serial.cpp ile
   birebir ayni olmali, aksi halde her paket checksum hatasi verir. */
static uint16_t crc16(const uint8_t *data, uint32_t len)
{
  uint16_t crc = 0xFFFF;
  while (len--) {
    crc ^= (uint16_t)(*data++) << 8;
    for (int i = 0; i < 8; i++) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else               crc = (uint16_t)(crc << 1);
    }
  }
  return crc;
}

void Pi_Link_Init(void)
{
  son_paket_ms = HAL_GetTick();
  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}

/* USART3'un TEK sahibi burasi. ASCII komutlar (komut.c) artik yalnizca
   USB CDC'den geldigi icin baska bir HAL_UART_RxCpltCallback yok. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) {
    sayac_bayt++;   /* USART3'te gercekten bir sey akip akmadigini gosterir */
    if (rx_byte == 0x00) {
      /* en son gelen cerceveyi tut, isleme gecikirse eskiyi at
         (gercek zamanli kontrolde en taze paket degerlidir) */
      if (rx_idx > 0) {
        memcpy(paket_kopya, rx_buf, rx_idx);
        paket_uzunluk = rx_idx;
        paket_hazir = 1;
      }
      rx_idx = 0;
    } else if (rx_idx < sizeof(rx_buf)) {
      rx_buf[rx_idx++] = rx_byte;
    } else {
      rx_idx = 0;   /* tasma: senkronu birakma, bir sonraki 0x00'i bekle */
    }
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}

static void Paket_Isle(const uint8_t *encoded, uint8_t len)
{
  uint8_t decoded[16];
  cobsr_decode_result r = cobsr_decode(decoded, sizeof(decoded), encoded, len);
  if (r.status != COBSR_DECODE_OK) { sayac_paket_hata++; return; }  /* bozuk cerceve */
  if (r.out_len != sizeof(KomutPaketi)) { sayac_paket_hata++; return; }

  KomutPaketi p;
  memcpy(&p, decoded, sizeof(p));

  uint8_t crc_alani[8];
  memcpy(crc_alani,     &p.left_vel_cmd,  4);
  memcpy(crc_alani + 4, &p.right_vel_cmd, 4);
  if (crc16(crc_alani, sizeof(crc_alani)) != p.checksum) { sayac_paket_hata++; return; }

  Pid_Aktif(1);
  Pid_Hedef(MOT1, p.left_vel_cmd  * RADS_TO_RPM);
  Pid_Hedef(MOT2, p.right_vel_cmd * RADS_TO_RPM);

  sayac_paket_gecerli++;
  son_left_cmd  = p.left_vel_cmd;
  son_right_cmd = p.right_vel_cmd;
  pi_aktif = 1;
  son_paket_ms = HAL_GetTick();
}

void Pi_Link_Guncelle(void)
{
  if (paket_hazir) {
    Paket_Isle(paket_kopya, paket_uzunluk);
    paket_hazir = 0;
  }

  if (huart3.RxState == HAL_UART_STATE_READY)
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);

  /* guvenlik: Pi baglantisi koparsa (kablo, yazilim coku) motorlari durdur */
  if (pi_aktif && (HAL_GetTick() - son_paket_ms > PI_LINK_ZAMANASIMI_MS)) {
    Pid_Aktif(0);
    Motor_HepsiDur();
    pi_aktif = 0;
  }

  /* Teshis: 1 sn'de bir USB CDC'ye durum ozeti bas. USART3'e hicbir sey
     yazmaz - Pi hattina karismadan, buradan ("bu makine") izlenebilir.
     nano.specs'te %f calismadigi icin (bu projede hep boyle) tamsayiya
     olcekleyip yazdiriyoruz: rad/s x1000. */
  if (HAL_GetTick() - son_rapor_ms >= 1000U) {
    son_rapor_ms = HAL_GetTick();

    int32_t l1000 = (int32_t)(son_left_cmd  * 1000.0f);
    int32_t r1000 = (int32_t)(son_right_cmd * 1000.0f);
    int32_t la = (l1000 < 0) ? -l1000 : l1000;
    int32_t ra = (r1000 < 0) ? -r1000 : r1000;

    printf("PiLink: bayt=%lu paket=%lu hata=%lu son_komut: L=%c%ld.%03ld R=%c%ld.%03ld rad/s (%s)\r\n",
           (unsigned long)sayac_bayt,
           (unsigned long)sayac_paket_gecerli,
           (unsigned long)sayac_paket_hata,
           (l1000 < 0) ? '-' : ' ', (long)(la / 1000), (long)(la % 1000),
           (r1000 < 0) ? '-' : ' ', (long)(ra / 1000), (long)(ra % 1000),
           pi_aktif ? "AKTIF" : "SESSIZ/ZAMANASIMI");
  }
}

void Pi_Link_TelemetriGonder(void)
{
  GeriBesleme g;
  g.left_vel  = ((float)Enkoder_RPMx100(MOT1) / 100.0f) * RPM_TO_RADS;
  g.right_vel = ((float)Enkoder_RPMx100(MOT2) / 100.0f) * RPM_TO_RADS;
  g.left_pos  = (float)Enkoder_Pozisyon(MOT1) * TICK_TO_RAD;
  g.right_pos = (float)Enkoder_Pozisyon(MOT2) * TICK_TO_RAD;

  uint8_t crc_alani[16];
  memcpy(crc_alani,      &g.left_vel,  4);
  memcpy(crc_alani + 4,  &g.right_vel, 4);
  memcpy(crc_alani + 8,  &g.left_pos,  4);
  memcpy(crc_alani + 12, &g.right_pos, 4);
  g.checksum = crc16(crc_alani, sizeof(crc_alani));

  uint8_t raw[sizeof(GeriBesleme)];
  memcpy(raw, &g, sizeof(g));

  uint8_t encoded[sizeof(GeriBesleme) + 4];
  cobsr_encode_result r = cobsr_encode(encoded, sizeof(encoded), raw, sizeof(raw));
  if (r.status != COBSR_ENCODE_OK) return;

  HAL_UART_Transmit(&huart3, encoded, (uint16_t)r.out_len, 10);
  uint8_t delim = 0x00;
  HAL_UART_Transmit(&huart3, &delim, 1, 10);
}
