/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define PC14_OSC32_IN_Pin GPIO_PIN_14
#define PC14_OSC32_IN_GPIO_Port GPIOC
#define PC15_OSC32_OUT_Pin GPIO_PIN_15
#define PC15_OSC32_OUT_GPIO_Port GPIOC
#define PH0_OSC_IN_Pin GPIO_PIN_0
#define PH0_OSC_IN_GPIO_Port GPIOH
#define PH1_OSC_OUT_Pin GPIO_PIN_1
#define PH1_OSC_OUT_GPIO_Port GPIOH
#define OTG_FS_PowerSwitchOn_Pin GPIO_PIN_0
#define OTG_FS_PowerSwitchOn_GPIO_Port GPIOC
#define LIN_H1_Pin GPIO_PIN_0
#define LIN_H1_GPIO_Port GPIOA
#define LIN_H2_Pin GPIO_PIN_1
#define LIN_H2_GPIO_Port GPIOA
#define SPI1_CS_Pin GPIO_PIN_4
#define SPI1_CS_GPIO_Port GPIOA
#define SPI1_SCK_Pin GPIO_PIN_5
#define SPI1_SCK_GPIO_Port GPIOA
#define SPI1_MISO_Pin GPIO_PIN_6
#define SPI1_MISO_GPIO_Port GPIOA
#define BOOT1_Pin GPIO_PIN_2
#define BOOT1_GPIO_Port GPIOB
#define LOAD_CELL_ENC_DT_Pin GPIO_PIN_7
#define LOAD_CELL_ENC_DT_GPIO_Port GPIOE
#define LOAD_CELL_ENC_DT_EXTI_IRQn EXTI9_5_IRQn
#define LOAD_CELL_CLK_Pin GPIO_PIN_8
#define LOAD_CELL_CLK_GPIO_Port GPIOE
#define MOT1_R_Pin GPIO_PIN_9
#define MOT1_R_GPIO_Port GPIOE
#define MOT1_L_Pin GPIO_PIN_11
#define MOT1_L_GPIO_Port GPIOE
#define MOT2_R_Pin GPIO_PIN_13
#define MOT2_R_GPIO_Port GPIOE
#define MOT2_L_Pin GPIO_PIN_14
#define MOT2_L_GPIO_Port GPIOE
#define TOF2_GPIO_Pin GPIO_PIN_15
#define TOF2_GPIO_GPIO_Port GPIOE
#define SPI2_CS_Pin GPIO_PIN_12
#define SPI2_CS_GPIO_Port GPIOB
#define IMU_SCK_Pin GPIO_PIN_13
#define IMU_SCK_GPIO_Port GPIOB
#define IMU_MISO_Pin GPIO_PIN_14
#define IMU_MISO_GPIO_Port GPIOB
#define IMU_MOSI_Pin GPIO_PIN_15
#define IMU_MOSI_GPIO_Port GPIOB
#define BUZZER_PIN_Pin GPIO_PIN_7
#define BUZZER_PIN_GPIO_Port GPIOC
#define PUS_DRDY_Pin GPIO_PIN_8
#define PUS_DRDY_GPIO_Port GPIOC
#define I2C3_SDA_Pin GPIO_PIN_9
#define I2C3_SDA_GPIO_Port GPIOC
#define I2C3_SCL_Pin GPIO_PIN_8
#define I2C3_SCL_GPIO_Port GPIOA
#define SWDIO_Pin GPIO_PIN_13
#define SWDIO_GPIO_Port GPIOA
#define SWCLK_Pin GPIO_PIN_14
#define SWCLK_GPIO_Port GPIOA
#define LIN_R_Pin GPIO_PIN_15
#define LIN_R_GPIO_Port GPIOA
#define UART4_TX_Pin GPIO_PIN_10
#define UART4_TX_GPIO_Port GPIOC
#define UART4_RX_Pin GPIO_PIN_11
#define UART4_RX_GPIO_Port GPIOC
#define LIN_L_Pin GPIO_PIN_3
#define LIN_L_GPIO_Port GPIOB
#define MOT1_ENC_A_Pin GPIO_PIN_4
#define MOT1_ENC_A_GPIO_Port GPIOB
#define MOT1_ENC_B_Pin GPIO_PIN_5
#define MOT1_ENC_B_GPIO_Port GPIOB
#define MOT2_ENC_B_Pin GPIO_PIN_6
#define MOT2_ENC_B_GPIO_Port GPIOB
#define MOT2_ENC_A_Pin GPIO_PIN_7
#define MOT2_ENC_A_GPIO_Port GPIOB
#define TOF1_GPIO_Pin GPIO_PIN_0
#define TOF1_GPIO_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
