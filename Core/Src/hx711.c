/*
 * hx711.c
 *
 *  Created on: Aug 26, 2026
 *      Author: osama
 */

#include "hx711.h"

#define HX711_TOTAL_PULSES 25u /* 24 data bits + 1 gain-select (channel A, gain 128) */

static volatile HX711_Handle_t hx_ = {0};

void HX711_Init(GPIO_TypeDef *dt_port, uint16_t dt_pin, GPIO_TypeDef *sck_port,
		uint16_t sck_pin, TIM_HandleTypeDef *clk_timer) {


	hx_.dt_port = dt_port;
	hx_.dt_pin = dt_pin;
	hx_.sck_port = sck_port;
	hx_.sck_pin = sck_pin;
	hx_.clk_timer = clk_timer;

	hx_.known_original = 182000;
	hx_.known_hx711 = 15906;
	hx_.tare = 8621589;
	HAL_GPIO_WritePin(sck_port, sck_pin, GPIO_PIN_SET);
	HAL_Delay(10);
	HAL_GPIO_WritePin(sck_port, sck_pin, GPIO_PIN_RESET);
	HAL_Delay(10);

	hx_.state = HX711_STATE_IDLE;

}

void HX711_EXTI_Callback() {
	/* DT just went low: a fresh conversion is ready. Stop it from
	 * re-triggering while we bit-bang SCK (DT toggles during clockout). */
	if (hx_.state != HX711_STATE_IDLE)
		return;

	hx_.state = HX711_STATE_ACQUIRE;
	hx_.bit_index = 0;
	hx_.sck_high = false;
	hx_.raw_shift = 0;

	HAL_TIM_Base_Start_IT(hx_.clk_timer);
}

void HX711_TimerISR() {
	if (hx_.state != HX711_STATE_ACQUIRE) {
		return;
	}

	if (!hx_.sck_high) {
		/* rising half of this pulse */
		HAL_GPIO_WritePin(hx_.sck_port, hx_.sck_pin, GPIO_PIN_SET);
		hx_.sck_high = true;
		return;
	}

	HAL_GPIO_WritePin(hx_.sck_port, hx_.sck_pin, GPIO_PIN_RESET);
	hx_.sck_high = false;

	if (hx_.bit_index < 24u) {
		hx_.raw_shift <<= 1;
		if (HAL_GPIO_ReadPin(hx_.dt_port, hx_.dt_pin) == GPIO_PIN_SET) {
			hx_.raw_shift |= 1u;
		}
		hx_.bit_index++;
		return;
	}

	HAL_TIM_Base_Stop_IT(hx_.clk_timer);
	hx_.state = HX711_STATE_CONVERT;
	hx_.convert_pending = true;
}

void HX711_Process() {
	if (hx_.state == HX711_STATE_CONVERT && hx_.convert_pending) {
		hx_.convert_pending = false;

		int32_t signed_raw = (int32_t) (hx_.raw_shift ^ 0x800000u);
		hx_.last_raw = signed_raw;

		float coefficient = hx_.known_original / hx_.known_hx711;
		hx_.weight_mg = (int32_t) ((signed_raw - hx_.tare) * coefficient);
		hx_.weight_mg = -hx_.weight_mg;
		hx_.state = HX711_STATE_SEND;

		hx_.state = HX711_STATE_IDLE;
	}

}

int32_t HX711_GetWeight() {
	return hx_.weight_mg;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == hx_.dt_pin) {
		HX711_EXTI_Callback();
	}
}

