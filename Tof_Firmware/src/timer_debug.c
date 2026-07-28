/*
 * timer_debug.c
 *
 *  Created on: Jul 20, 2026
 *      Author: osama
 */


#include "timer_debug.h"

#ifdef TOF_TIMER_DEBUG
extern UART_HandleTypeDef VL53L1X_UART_PORT;

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&VL53L1X_UART_PORT,
                      (uint8_t *)ptr,
                      len,
                      HAL_MAX_DELAY);

    return len;
}

void tof_timer_init(TIM_HandleTypeDef *instance) {
	HAL_TIM_Base_Start(instance);
}

void profile_print(const char *name, const tof_profile_t *profile)
{
    float avg_ms = 0.0f;

    if (profile->calls != 0)
    {
        avg_ms = ((float)profile->total_time / profile->calls) * 0.1f;
    }

    printf("[%s] Time: %.2f ms, Max: %.2f ms, Avg: %.2f ms\r\n",
           name,
           profile->last_time,
           profile->max_time * 0.1f,
           avg_ms);
}
#endif
