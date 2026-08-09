/*
 * linear_motor.c
 *
 *  Created on: Aug 6, 2026
 *      Author: osama
 */

#include "linear_motor.h"

extern TIM_HandleTypeDef LINEAR_MOTOR_ENC_TIM;
extern TIM_HandleTypeDef LINEAR_MOTOR_TIM;
extern TIM_HandleTypeDef LINEAR_MOTOR_IT_TIM;

static int32_t last_raw_tick = 0;
static int32_t accum_ticks = 0;
static int32_t goal_ticks = 0;
static linear_direction_t direction;
static uint8_t is_moving = 0;
static int32_t debug_error = 0;
static int32_t dbg_goal_ticks = 0;

#define LINEAR_MOTOR_PWM 80.0f
#define LINEAR_MOTOR_MAX_TICKS 	24000

static volatile int8_t is_driving = 0;

void LM_Init() {

	HAL_TIM_Encoder_Start(&LINEAR_MOTOR_ENC_TIM, TIM_CHANNEL_ALL);
	__HAL_TIM_SET_COUNTER(&LINEAR_MOTOR_ENC_TIM, 0);

	HAL_TIM_PWM_Start(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_R_CH);
	HAL_TIM_PWM_Start(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_L_CH);

	HAL_TIM_Base_Start_IT(&LINEAR_MOTOR_IT_TIM);
}

void LM_CalSample(void) {
	uint16_t raw16 = (uint16_t) __HAL_TIM_GET_COUNTER(&LINEAR_MOTOR_ENC_TIM);
	int16_t delta16 = (int16_t) (raw16 - (uint16_t) last_raw_tick);
	last_raw_tick = raw16;
	accum_ticks += delta16;
}

void LM_SetGoal(int32_t abs_ticks) {
	int32_t clamped_target = abs_ticks;
	if (clamped_target > LINEAR_MOTOR_MAX_TICKS)
		clamped_target = LINEAR_MOTOR_MAX_TICKS;
	else if (clamped_target < -LINEAR_MOTOR_MAX_TICKS)
		clamped_target = -LINEAR_MOTOR_MAX_TICKS;

	if (is_moving && clamped_target == goal_ticks) {
		return;
	}

	goal_ticks = clamped_target;
	dbg_goal_ticks = goal_ticks;

	int32_t delta = goal_ticks - accum_ticks;
	if (delta == 0) {
		is_moving = 0;
		LM_Stop();
		return;
	}

	direction = (delta > 0) ? FORWARD : BACKWARD;
	is_moving = 1;

	LM_Drive(direction);
}

void LM_Update() {
	if (!is_moving) {
		return;
	}

	LM_CalSample();

	int32_t error = goal_ticks - accum_ticks;
	debug_error = error;
	if ((direction == FORWARD && error <= 0)
			|| (direction == BACKWARD && error >= 0)) {
		LM_Stop();
		is_moving = 0;
	}
}

void LM_Drive(linear_direction_t dir) {
	float d = (dir == FORWARD) ? LINEAR_MOTOR_PWM : -LINEAR_MOTOR_PWM;

	is_driving = 1;

	uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&LINEAR_MOTOR_TIM);
	float mag = (d < 0.0f) ? -d : d;
	uint32_t ccr = (uint32_t) (mag * (float) (arr + 1U) / 100.0f);

	if (d >= 0.0f) {
		__HAL_TIM_SET_COMPARE(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_L_CH, 0);
		__HAL_TIM_SET_COMPARE(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_R_CH, ccr);
	} else {
		__HAL_TIM_SET_COMPARE(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_R_CH, 0);
		__HAL_TIM_SET_COMPARE(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_L_CH, ccr);
	}
}

void LM_Stop(void) {
	__HAL_TIM_SET_COMPARE(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_L_CH, 0);
	__HAL_TIM_SET_COMPARE(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_R_CH, 0);
}

int32_t LM_GetTicks(void) {
	return accum_ticks;
}

