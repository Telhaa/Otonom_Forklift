#ifndef TOF_TYPES_H
#define TOF_TYPES_H

#include <helpers.h>
#include "vl53l1_platform.h"


#define SENSOR_COUNT		1

#ifdef TOF_TIMER_DEBUG
typedef struct
{
    uint32_t total_time;
    uint32_t max_time;
    uint32_t calls;
    uint32_t last_time;
} tof_profile_t;

typedef struct
{
    tof_profile_t init;
    tof_profile_t idle;
    tof_profile_t ranging;
    tof_profile_t recovering;
    tof_profile_t reconfigure;
    tof_profile_t state_machine;
} tof_debug_profile_t;
#endif // TOF_TIMER_DEBUG

typedef enum {
	TOF_DEINIT, TOF_INIT, TOF_IDLE, TOF_RANGING, TOF_RECOVERING, TOF_RECONFIGURE,
} tof_state_t;

#pragma pack(push, 1)
typedef struct {
	uint8_t sensor_id;
	uint16_t mode;
	int16_t calibration;
	uint16_t sample_rate;
	bool needs_calibration;
	bool has_changed;
}tof_settings_t;
#pragma pack(pop)

typedef struct {
	uint16_t dev;
	GPIO_TypeDef *xshut_port;
	uint16_t xshut_pin;

	tof_state_t state;
	uint16_t last_range;

	tof_settings_t settings;
	bool pending_settings;

	uint32_t recovery_tick;
	i2c_error_t last_i2c_error;
	uint8_t error_count;
	uint8_t recovery_pulse_started; // tracks which phase of the XSHUT pulse we're in
	uint8_t recovery_attempts;

#ifdef TOF_TIMER_DEBUG
	tof_debug_profile_t debug_profile;
#endif
} tof_ctx_t;

#endif // TOF_TYPES_H
