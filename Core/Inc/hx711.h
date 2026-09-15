#ifndef HX711_H
#define HX711_H

#include <stdbool.h>
#include <stdint.h>

#include "main.h"

typedef enum {
	HX711_STATE_IDLE, HX711_STATE_ACQUIRE, HX711_STATE_CONVERT, HX711_STATE_SEND
} HX711_State_t;

typedef struct {
	GPIO_TypeDef *dt_port;
	uint16_t dt_pin;
	GPIO_TypeDef *sck_port;
	uint16_t sck_pin;
	TIM_HandleTypeDef *clk_timer;

	volatile HX711_State_t state;
	volatile uint8_t bit_index;
	volatile bool sck_high;
	volatile uint32_t raw_shift;
	volatile bool convert_pending;

	/* calibration */
	int32_t tare;
	float known_original;
	float known_hx711;
	int32_t last_raw;
	int32_t weight_mg;

} HX711_Handle_t;

void HX711_Init(GPIO_TypeDef *dt_port, uint16_t dt_pin, GPIO_TypeDef *sck_port,
		uint16_t sck_pin, TIM_HandleTypeDef *clk_timer);

void HX711_Process();

void HX711_EXTI_Callback();
void HX711_TimerISR();
int32_t HX711_GetWeight();
#endif /* HX711_H */
