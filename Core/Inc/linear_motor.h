/*
 * linear_motor.h
 *
 *  Created on: Aug 6, 2026
 *      Author: osama
 */

#ifndef INC_LINEAR_MOTOR_H_
#define INC_LINEAR_MOTOR_H_


#include "main.h"

#define LINEAR_MOTOR_ENC_TIM		htim5
#define LINEAR_MOTOR_TIM			htim2
#define LINEAR_MOTOR_IT_TIM			htim6
#define LINEAR_MOTOR_R_CH			TIM_CHANNEL_1
#define LINEAR_MOTOR_L_CH			TIM_CHANNEL_2


typedef enum {
	FORWARD = 1,
	BACKWARD = -1
}linear_direction_t;


typedef struct {
    float Kp;
    float Ki;
    float Ts;           // loop period in seconds
    float integral;
    float out_min;
    float out_max;
} PI_Controller;

void LM_Init(void);
void LM_Drive(linear_direction_t dir);
int32_t LM_GetTicks(void);
void LM_Update(void);
void LM_Stop(void);
void LM_SetGoal(int32_t req_ticks);
void LM_CalSample(void);
uint8_t LM_IsDriving(void);
#endif /* INC_LINEAR_MOTOR_H_ */
