/*
 * tof_state.c
 *
 *  Created on: Jul 1, 2026
 *      Author: osama
 */

#include <helpers.h>
#include "tof_state.h"

#include "timer_debug.h"
#include "debug_printer.h"
#include "VL53L1X_api.h"
#include "VL53L1X_calibration.h"
#include "vl53l1_platform.h"

#define CALIBRATED_OFFSET 			16
#define SHORT_DISTANCE_MODE			1
#define TIMING_BUDGET				100
#define INIT_SENSOR_I2C_SLAVE_ID 	0x52
#define CALIBRATION_TARGET_DISTANCE 140  	// recommended target distance  (mm) to perform calibration on mentioned in the datasheet

#define TOF_ERROR_THRESHOLD     	5
#define TOF_XSHUT_LOW_MS         	100    // datasheet min reset pulse width
#define TOF_BOOT_DELAY_MS        	200    // sensor boot time after XSHUT goes high
#define TOF_MAX_RECOVERY_ATTEMPTS 	3

extern I2C_HandleTypeDef VL53L1__PORT;

static uint8_t VL53L1__Xshut(uint16_t dev, GPIO_PinState level,
		GPIO_TypeDef *gpio_port, uint16_t xshut_pin) {
	uint8_t sensorStatus = 0;
	uint8_t status = 0;
	HAL_GPIO_WritePin(gpio_port, xshut_pin, level);
	HAL_Delay(TOF_XSHUT_LOW_MS);
	if (level) {
		while (!(sensorStatus & 0x01)) {
			status = VL53L1X_BootState(dev, &sensorStatus);
			HAL_Delay(50);
		}
	}
	return (status);
}

static void tof_deinit(tof_ctx_t *sensor) {
	uint8_t status = 0;
	status |= VL53L1X_StopRanging(sensor->dev);
	VL53L1__Xshut(sensor->dev, GPIO_PIN_RESET, sensor->xshut_port,
			sensor->xshut_pin);
	sensor->state = TOF_INIT;
}

static void tof_init(tof_ctx_t *sensor) {
	uint8_t status = 0;

	VL53L1__Xshut(INIT_SENSOR_I2C_SLAVE_ID, GPIO_PIN_SET, sensor->xshut_port,
			sensor->xshut_pin);


	VL53L1X_SetI2CAddress(INIT_SENSOR_I2C_SLAVE_ID, sensor->dev);

	status |= VL53L1X_SensorInit(sensor->dev);
	status |= VL53L1X_SetOffset(sensor->dev, sensor->settings.calibration);
	status |= VL53L1X_SetDistanceMode(sensor->dev, sensor->settings.mode);
	status |= VL53L1X_SetTimingBudgetInMs(sensor->dev,
			sensor->settings.sample_rate);
	status |= VL53L1X_SetInterMeasurementInMs(sensor->dev,
			sensor->settings.sample_rate);

	if (status != 0) {
		sensor->last_i2c_error = VL53L1_GetLastI2CError();
		sensor->error_count = TOF_ERROR_THRESHOLD; // force recovery, don't pretend we're ready
		sensor->state = TOF_RECOVERING;
		sensor->recovery_tick = HAL_GetTick();
		sensor->dev = INIT_SENSOR_I2C_SLAVE_ID;
		return;
	}

	sensor->error_count = 0;
	sensor->state = TOF_IDLE;
}

static void tof_idle(tof_ctx_t *sensor) {
	uint8_t status = 0;
	status = VL53L1X_StartRanging(sensor->dev);

	if (status != 0) {
		sensor->last_i2c_error = VL53L1_GetLastI2CError();
		sensor->error_count++;
		if (sensor->error_count >= TOF_ERROR_THRESHOLD) {
			sensor->state = TOF_RECOVERING;
			sensor->recovery_tick = HAL_GetTick();
		}
		return; // stay in TOF_IDLE, retry next tick, unless threshold hit
	}
	sensor->state = TOF_RANGING;
}

static void tof_ranging(tof_ctx_t *sensor) {
	uint8_t isDataReady = 0;
	uint16_t distance = 0;
	uint8_t status = 0;
	status |= VL53L1X_CheckForDataReady(sensor->dev, &isDataReady);

	if (status == 0 && isDataReady) {
		status |= VL53L1X_GetDistance(sensor->dev, &distance);
		status |= VL53L1X_ClearInterrupt(sensor->dev);
	}

	if (status != 0) {
		sensor->last_i2c_error = VL53L1_GetLastI2CError();
		sensor->error_count = (sensor->last_i2c_error == TOF_I2C_ERR_NACK) ?
		TOF_ERROR_THRESHOLD   // no point retrying a dead device
				: sensor->error_count + 1;
	} else if (isDataReady) {
		sensor->last_range = distance;
		sensor->error_count = 0;
		sensor->last_i2c_error = TOF_I2C_ERR_NONE;
	}

	if (sensor->error_count >= TOF_ERROR_THRESHOLD) {
		sensor->state = TOF_RECOVERING;
		sensor->recovery_tick = HAL_GetTick();
	}
}

static void tof_recovering(tof_ctx_t *sensor) {
	if (!sensor->recovery_pulse_started) {
		// Phase 1: entering recovery — stop ranging, assert XSHUT low
		VL53L1X_StopRanging(sensor->dev); // best-effort, ignore status — see note below
		VL53L1__Xshut(sensor->dev, GPIO_PIN_RESET, sensor->xshut_port,
				sensor->xshut_pin);

		sensor->recovery_tick = HAL_GetTick();
		sensor->recovery_pulse_started = 1;
		return;
	}

	uint32_t elapsed = HAL_GetTick() - sensor->recovery_tick;

	if (elapsed < TOF_XSHUT_LOW_MS) {
		// still holding reset low — nothing to do yet
		return;
	}

	if (elapsed < TOF_XSHUT_LOW_MS + TOF_BOOT_DELAY_MS) {
		// Phase 2: release XSHUT, let the sensor boot
		HAL_GPIO_WritePin(sensor->xshut_port, sensor->xshut_pin, GPIO_PIN_SET);
		return;
	}

	// Phase 3: boot delay elapsed — decide whether to retry init or give up
	sensor->recovery_pulse_started = 0; // reset for next time this state is entered
	sensor->recovery_attempts++;

	if (sensor->recovery_attempts >= TOF_MAX_RECOVERY_ATTEMPTS) {
		sensor->state = TOF_RANGING;
		return;
	}

	sensor->error_count = 0;
	sensor->state = TOF_INIT;
	return;
}

// TODO: Receive packets from a single board pc and confirm the reconfigure works
static void tof_reconfigure(tof_ctx_t *sensor) {
	int16_t calibration = 0;
	uint16_t timing_budget = 0;
	uint16_t mode = 1;

	VL53L1X_GetOffset(sensor->dev, &calibration);
	VL53L1X_GetTimingBudgetInMs(sensor->dev, &timing_budget);

	VL53L1X_GetDistanceMode(sensor->dev, &mode);

#ifdef DEBUG_PRINT
	dbg_print("\n=== TOF RECONFIGURE ===\n");
	dbg_print("Current timing budget : %u ms\n", timing_budget);
	dbg_print("Requested timing      : %u ms\n",
			sensor->settings.sample_rate);

	dbg_print("Current mode          : %u\n", mode);
	dbg_print("Requested mode        : %u\n",
			sensor->settings.mode);

	dbg_print("Current calibration   : %d\n", calibration);
	dbg_print("Requested calibration : %d\n",
			sensor->settings.calibration);

	dbg_print("Needs calibration     : %u\n",
			sensor->settings.needs_calibration);
#endif

	if (sensor->settings.sample_rate != timing_budget) {
#ifdef DEBUG_PRINT
		dbg_print("Updating timing budget...\n");
#endif
		VL53L1X_SetTimingBudgetInMs(sensor->dev,
				sensor->settings.sample_rate);

		VL53L1X_SetInterMeasurementInMs(sensor->dev,
				sensor->settings.sample_rate);

#ifdef DEBUG_PRINT
		dbg_print("Timing updated.\n");
#endif
	}

	if (sensor->settings.mode != mode) {
#ifdef DEBUG_PRINT
		dbg_print("Changing distance mode %u -> %u\n",
				mode,
				sensor->settings.mode);
#endif
		VL53L1X_SetDistanceMode(sensor->dev,
				sensor->settings.mode);
	}

	if (sensor->settings.calibration != calibration) {
#ifdef DEBUG_PRINT
		dbg_print("Calibration mismatch (%d != %d), reinitializing sensor.\n",
				calibration,
				sensor->settings.calibration);
#endif
		tof_deinit(sensor);
		tof_init(sensor);
		tof_idle(sensor);

#ifdef DEBUG_PRINT
		dbg_print("Sensor reinitialized.\n");
#endif
		return;
	}

	// PERFORM CALIBRATION
	if (sensor->settings.needs_calibration) {
#ifdef DEBUG_PRINT
		dbg_print("Starting offset calibration...\n");
#endif

		int16_t new_calibration = 0;

#ifdef DEBUG_PRINT
		dbg_print("Driving XSHUT low.\n");
#endif
		VL53L1__Xshut(sensor->dev,
				GPIO_PIN_RESET,
				sensor->xshut_port,
				sensor->xshut_pin);

		HAL_Delay(TOF_XSHUT_LOW_MS);

#ifdef DEBUG_PRINT
		dbg_print("Driving XSHUT high.\n");
#endif
		VL53L1__Xshut(INIT_SENSOR_I2C_SLAVE_ID,
				GPIO_PIN_SET,
				sensor->xshut_port,
				sensor->xshut_pin);

#ifdef DEBUG_PRINT
		dbg_print("Initializing sensor...\n");
#endif
		VL53L1X_SensorInit(sensor->dev);

#ifdef DEBUG_PRINT
		dbg_print("Calibrating at target distance %d mm...\n",
				CALIBRATION_TARGET_DISTANCE);
#endif

		VL53L1X_CalibrateOffset(sensor->dev,
				CALIBRATION_TARGET_DISTANCE,
				&new_calibration);

#ifdef DEBUG_PRINT
		dbg_print("Calibration complete. New offset = %d\n",
				new_calibration);
#endif

		sensor->settings.calibration = new_calibration;

		tof_idle(sensor);

#ifdef DEBUG_PRINT
		dbg_print("Sensor returned to idle state.\n");
#endif
	}

	sensor->state = TOF_RANGING;

#ifdef DEBUG_PRINT
	dbg_print("Sensor state -> TOF_RANGING\n");
	dbg_print("==========================\n");
#endif
}
/*
 * Guarantees only one sensor is live at the default 0x52 address
 * at a time, so SetI2CAddress can't collide across sensors.
 */
/*
 * Call this once at startup, before entering the main loop that
 * Guarantees only one sensor is live at the default 0x52 address
 * at a time, so SetI2CAddress can't collide across sensors.
 */
void tof_boot_sequence(tof_ctx_t *sensors, int sensor_count) {

#ifdef TOF_TIMER_DEBUG
	PROFILE_START();
#endif

	for (int i = 0; i < sensor_count; i++) {
		VL53L1__Xshut(sensors[i].dev, GPIO_PIN_RESET, sensors[i].xshut_port,
				sensors[i].xshut_pin);
	}
	HAL_Delay(TOF_XSHUT_LOW_MS);

	for (int i = 0; i < sensor_count; i++) {
		sensors[i].state = TOF_INIT;
		sensors[i].recovery_pulse_started = 0;
		sensors[i].recovery_attempts = 0;
		sensors[i].error_count = 0;
		sensors[i].settings.mode = SHORT_DISTANCE_MODE;
		sensors[i].settings.calibration = CALIBRATED_OFFSET;
		sensors[i].settings.sample_rate = TIMING_BUDGET;

		tof_init(&sensors[i]);
		HAL_Delay(TOF_BOOT_DELAY_MS);

		tof_idle(&sensors[i]);
#ifdef TOF_TIMER_DEBUG
		PROFILE_END(sensors[i].debug_profile.init);
		("[TOF_BOOT_SEQUENCE] Time: %lu ms\r\n", sensors[i].debug_profile.init.last_time);
#endif
	}

}

void tof_state_machine(tof_ctx_t *sensors, int sensor_count) {

	for (int i = 0; i < sensor_count; i++) {
		tof_ctx_t *sensor = &sensors[i];

		if (sensor->pending_settings) {
			if (sensor->state == TOF_IDLE || sensor->state == TOF_RANGING) {

				__disable_irq();
				tof_settings_t snapshot = sensor->settings; // atomic w.r.t. this ISR now
				sensor->pending_settings = false;
				__enable_irq();
				sensor->settings = snapshot;
				sensor->state = TOF_RECONFIGURE;
			}
		}

		switch (sensor->state) {

		case TOF_DEINIT: {
			tof_deinit(sensor);
			break;
		}
		case TOF_INIT: {
#ifdef TOF_TIMER_DEBUG
			PROFILE_START();
			tof_init(sensor);
			PROFILE_END(sensor->debug_profile.init);
			profile_print("TOF_INIT", &sensor->debug_profile.init);
#else
		    tof_init(sensor);
		#endif
			break;
		}

		case TOF_IDLE: {
#ifdef TOF_TIMER_DEBUG
			PROFILE_START();
			tof_idle(sensor);
			PROFILE_END(sensor->debug_profile.idle);
			profile_print("TOF_IDLE", &sensor->debug_profile.idle);
#else
		    tof_idle(sensor);
		#endif
			break;
		}

		case TOF_RANGING: {
#ifdef TOF_TIMER_DEBUG
			PROFILE_START();
			tof_ranging(sensor);
			PROFILE_END(sensor->debug_profile.ranging);
			profile_print("TOF_RANGING", &sensor->debug_profile.ranging);
#else
		    tof_ranging(sensor);
		#endif
			break;
		}

		case TOF_RECOVERING: {
#ifdef TOF_TIMER_DEBUG
			PROFILE_START();
			tof_recovering(sensor);
			PROFILE_END(sensor->debug_profile.recovering);
			profile_print("TOF_RECOVERING", &sensor->debug_profile.recovering);


#else
		    tof_recovering(sensor);
		#endif
			break;
		}

		case TOF_RECONFIGURE: {
#ifdef TOF_TIMER_DEBUG
			PROFILE_START();
			tof_reconfigure(sensor);
			PROFILE_END(sensor->debug_profile.reconfigure);
			profile_print("TOF_RECONFIGURE", &sensor->debug_profile.reconfigure);

#else
		    tof_reconfigure(sensor);
		#endif
			break;
		}
		}
	}
}
