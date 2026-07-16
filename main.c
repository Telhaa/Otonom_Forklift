/*
 * MOT1_Surme - STM32F407 + BTS7960B + 63ZYT24-95 Encoderli Motor
 * ---------------------------------------------------------------
 * TIM1  : 20 kHz PWM  -> PE9  = TIM1_CH1 = MOT1_R (RPWM)
 *                        PE11 = TIM1_CH2 = MOT2_L (LPWM)
 * TIM3  : Encoder modu -> PC6 = TIM3_CH1 = MOT1_A
 *                        PB5  = TIM3_CH2 = MOT1_B
 * USART2: PA2 (TX), PA3 (RX), 115200 baud -> seri ekrana aci yazdirma
 *
 * Saat ayari: 8 MHz HSE -> PLL -> 168 MHz SYSCLK (F407 Discovery)
 * APB2 timer clock = 168 MHz (TIM1), APB1 timer clock = 84 MHz (TIM3)
 */

#include "stm32f4xx_hal.h"
#include <stdio.h>

/* ==================== ENCODER PARAMETRESI ====================
 * PPR = Encoderin BIR kanalinin bir turdaki pals sayisi (datasheet'ten).
 * x4 sayma kullandigimiz icin bir turdaki toplam sayim CPR = 4 * PPR olur.
 *
 * PPR'yi bilmiyorsaniz KALIBRASYON yapin:
 *   1) Asagida ENCODER_CPR yerine gecici olarak 65536 yazin (ARR = 65535).
 *   2) Motor milini ELLE tam 1 tur cevirin, seri ekrandaki "CNT" degerine bakin.
 *   3) Okudugunuz sayi = gercek CPR. Onu buraya yazin.
 */
#define ENCODER_PPR   100U                 /* <-- KENDI MOTORUNUZA GORE DEGISTIRIN */
#define ENCODER_CPR   (4U * ENCODER_PPR)   /* x4 modda tur basina sayim */

/* 20 kHz PWM: 168 MHz / (8399+1) = 20 000 Hz */
#define PWM_ARR       8399U

TIM_HandleTypeDef htim1;   /* PWM  */
TIM_HandleTypeDef htim3;   /* Encoder */
UART_HandleTypeDef huart2; /* Seri port */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void Error_Handler(void);

/* printf ciktisini USART2'ye yonlendir (CubeIDE / newlib) */
int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
  return len;
}

/* ---- Motor kontrol: yuzde 0-100 duty ile saat yonu (CW) ---- */
void Motor_CW(uint8_t duty_percent)
{
  if (duty_percent > 100) duty_percent = 100;
  uint32_t ccr = ((uint32_t)duty_percent * (PWM_ARR + 1U)) / 100U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr); /* MOT1_R = PWM  */
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);   /* MOT2_L = 0    */
}

void Motor_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
}

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();

  /* PWM kanallarini baslat (TIM1 gelismis timer: MOE biti HAL icinde set edilir) */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  /* Encoder sayacini baslat */
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  __HAL_TIM_SET_COUNTER(&htim3, 0);   /* baslangic pozisyonu = 0 derece */

  printf("\r\nMOT1_Surme basladi. CPR=%lu\r\n", (unsigned long)ENCODER_CPR);

  Motor_CW(30);   /* %30 duty ile saat yonunde dondur */

  while (1)
  {
    uint32_t cnt = __HAL_TIM_GET_COUNTER(&htim3);      /* 0 .. CPR-1 */

    /* Aciyi tam sayi aritmetigiyle hesapla (float printf ayari gerekmesin):
       aci_x10 = derecenin 10 kati -> 3600 = 360.0 derece */
    uint32_t aci_x10 = (cnt * 3600U) / ENCODER_CPR;

    /* TIM3 DIR biti: 0 = yukari sayiyor, 1 = asagi sayiyor */
    const char *yon = (htim3.Instance->CR1 & TIM_CR1_DIR) ? "CCW" : "CW ";

    printf("CNT: %5lu | Aci: %3lu.%lu derece | Yon: %s\r\n",
           (unsigned long)cnt,
           (unsigned long)(aci_x10 / 10U),
           (unsigned long)(aci_x10 % 10U),
           yon);

    HAL_Delay(100);   /* saniyede 10 olcum yazdir */
  }
}

/* ==================== TIM1: 20 kHz PWM ==================== */
static void MX_TIM1_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim1.Instance               = TIM1;
  htim1.Init.Prescaler         = 0;                      /* 168 MHz dogrudan     */
  htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim1.Init.Period            = PWM_ARR;                /* 8399 -> 20 kHz       */
  htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

  sConfigOC.OCMode       = TIM_OCMODE_PWM1;   /* CNT < CCR iken cikis HIGH */
  sConfigOC.Pulse        = 0;                 /* baslangic duty = 0        */
  sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();

  /* PE9 -> TIM1_CH1, PE11 -> TIM1_CH2 (AF1) */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin       = GPIO_PIN_9 | GPIO_PIN_11;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_NOPULL;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
}

/* ==================== TIM3: Encoder Modu ==================== */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};

  htim3.Instance           = TIM3;
  htim3.Init.Prescaler     = 0;
  htim3.Init.CounterMode   = TIM_COUNTERMODE_UP;
  htim3.Init.Period        = ENCODER_CPR - 1U;  /* sayac tam 1 turda sifirlanir  */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;  /* A ve B'nin tum kenarlari = x4 */
  sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter    = 10;                    /* parazit filtresi (0-15)       */
  sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter    = 10;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) Error_Handler();

  /* PC6 -> TIM3_CH1 (MOT1_A), PB5 -> TIM3_CH2 (MOT1_B), AF2 */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;      /* hall/acik kollektor cikislar icin */
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;

  GPIO_InitStruct.Pin = GPIO_PIN_6;             /* PC6 */
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5;             /* PB5 */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* ==================== USART2: 115200 8N1 ==================== */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance          = USART2;
  huart2.Init.BaudRate     = 115200;
  huart2.Init.WordLength   = UART_WORDLENGTH_8B;
  huart2.Init.StopBits     = UART_STOPBITS_1;
  huart2.Init.Parity       = UART_PARITY_NONE;
  huart2.Init.Mode         = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();

  /* PA2 = TX, PA3 = RX (AF7) */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_NOPULL;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static void MX_GPIO_Init(void)
{
  /* Timer/UART init fonksiyonlari kendi GPIO'larini aciyor.
     BTS7960'in R_EN ve L_EN pinlerini 3.3V'a sabit baglayin
     veya buraya bir GPIO cikisi ekleyip HIGH yapin. */
}

/* Timer/UART cevre birim saatleri (CubeMX bunlari msp dosyasina koyar) */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1) __HAL_RCC_TIM1_CLK_ENABLE();
}
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3) __HAL_RCC_TIM3_CLK_ENABLE();
}
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) __HAL_RCC_USART2_CLK_ENABLE();
}

/* ==================== 168 MHz saat ayari (8 MHz HSE) ==================== */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM       = 8;
  RCC_OscInitStruct.PLL.PLLN       = 336;
  RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;   /* 168 MHz */
  RCC_OscInitStruct.PLL.PLLQ       = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;   /* 168 MHz */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;     /* 42 MHz (timer 84)  */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;     /* 84 MHz (timer 168) */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

static void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}
