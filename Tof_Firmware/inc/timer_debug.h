#ifndef TIMER_DEBUG_H
#define TIMER_DEBUG_H

#include "helpers.h"
#include "tof_types.h"

#ifdef TOF_TIMER_DEBUG
#include <stdio.h>

extern TIM_HandleTypeDef VL53L1X_TIM_PORT;



#define PROFILE_START()                        \
    uint32_t __profile_start =                 \
        __HAL_TIM_GET_COUNTER(&VL53L1X_TIM_PORT)

#define PROFILE_END(profile)                   \
    do {                                       \
        uint32_t elapsed =                     \
            __HAL_TIM_GET_COUNTER(&VL53L1X_TIM_PORT) -    \
            __profile_start;                   \
        profile_update(&(profile), elapsed);   \
    } while (0)





static inline void profile_update(tof_profile_t *profile, uint32_t elapsed)
{
    profile->calls++;
    profile->last_time = elapsed;
    profile->total_time += elapsed;
    if (elapsed > profile->max_time)
        profile->max_time = elapsed;

}

void tof_timer_init(TIM_HandleTypeDef *instance);
void profile_print(const char *name, const tof_profile_t *profile);

#else

#define PROFILE_START()
#define PROFILE_END(profile)

#endif // TOF_TIMER_DEBUG
#endif // TIMER_DEBUG_H
