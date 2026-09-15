/*
 * led.h
 *
 *  Created on: Aug 27, 2026
 *      Author: osama
 */

#ifndef INC_LED_H_
#define INC_LED_H_
#include "main.h"


#define MAX_LED 120
#define LED_TIM_ACTIVE_CHANNEL	HAL_TIM_ACTIVE_CHANNEL_1
#define LED_TIM_CHANNEL			TIM_CHANNEL_1
#define MAX_BRIGHTNESS			45

void Set_LED(int LEDnum, int Red, int Green, int Blue);
void Set_Brightness(int LEDnum, int brightness);
void WS2811_Send(TIM_HandleTypeDef *htim, uint32_t Channel);
void update_state(uint8_t mission_state);
void update_leds();

#endif /* INC_LED_H_ */
