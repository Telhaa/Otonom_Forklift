/*
 * linear_motor.c
 *
 *  Created on: Aug 6, 2026
 *      Author: osama
 */

#include "linear_motor.h"

extern TIM_HandleTypeDef LINEAR_MOTOR_ENC_TIM;
extern TIM_HandleTypeDef LINEAR_MOTOR_TIM;

static int32_t s_cal_last_raw = 0;
static int32_t s_cal_accum_ticks = 0;
static int32_t goal_ticks = 0;
static linear_direction_t s_cal_dir;
static uint8_t s_moving = 0;

#define LINEAR_MOTOR_PWM 80.0f
#define LINEAR_MOTOR_MAX_TICKS 	24000

void LM_Init() {

	HAL_TIM_Encoder_Start(&LINEAR_MOTOR_ENC_TIM, TIM_CHANNEL_ALL);
	__HAL_TIM_SET_COUNTER(&LINEAR_MOTOR_ENC_TIM, 0);

	HAL_TIM_PWM_Start(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_R_CH);
	HAL_TIM_PWM_Start(&LINEAR_MOTOR_TIM, LINEAR_MOTOR_L_CH);

	s_cal_last_raw = 0;
	s_cal_accum_ticks = 0;
	goal_ticks = 0;
	s_moving = 0;
}

void LM_CalSample(void) {
	uint16_t raw16 = (uint16_t) __HAL_TIM_GET_COUNTER(&LINEAR_MOTOR_ENC_TIM);
	int16_t delta16 = (int16_t) (raw16 - (uint16_t) s_cal_last_raw);
	s_cal_last_raw = raw16;
	s_cal_accum_ticks += delta16;
}

void LM_SetGoal(int32_t delta_ticks) {
	if (delta_ticks == 0) {
		return;
	}

	goal_ticks = s_cal_accum_ticks + delta_ticks;

	if(goal_ticks > LINEAR_MOTOR_MAX_TICKS)
		goal_ticks = LINEAR_MOTOR_MAX_TICKS;
	else if(goal_ticks < -LINEAR_MOTOR_MAX_TICKS)
		goal_ticks = -LINEAR_MOTOR_MAX_TICKS;

	s_cal_dir = (delta_ticks > 0) ? FORWARD : BACKWARD;
	s_moving = 1;

	LM_Drive(s_cal_dir);
}

void LM_Update() {
	if (!s_moving) {
		return;
	}

	LM_CalSample();

	int32_t error = goal_ticks - s_cal_accum_ticks;

	if ((s_cal_dir == FORWARD && error <= 0)
			|| (s_cal_dir == BACKWARD && error >= 0)) {
		LM_Stop();
		s_moving = 0;
	}
}

void LM_Drive(linear_direction_t dir) {
	float d = (dir == FORWARD) ? LINEAR_MOTOR_PWM : -LINEAR_MOTOR_PWM;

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
	return s_cal_accum_ticks;
}

