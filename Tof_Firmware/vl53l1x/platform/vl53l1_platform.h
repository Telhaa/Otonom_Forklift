/**
 * @file  vl53l1_platform.h
 * @brief Those platform functions are platform dependent and have to be implemented by the user
 *
 * About customization
 *      Author: mauro
 *	rel. 2.00
 *
 * How to use it:
 * Set the below configuration steps 1 to 5.
 * then add in main.c:
 *
 * VL53L1__Init()
 *
 * to enable the device followed by
 *
 * VL53L1__InitGesture();
 *
 * if using library handling gestures and/or gesture menus.
 *
 * Finally add:
 *
 * VL53L1X_StartRanging(VL53L1__ADDR);
 *
 * enabling ranging before entering into main loop
 *
 * more info on https://www.youtube.com/playlist?list=PL6Fwy7aR3zSlArL6TJnSjWSbKmxM5BHnb
 *
 */
 
#ifndef _VL53L1_PLATFORM_H_
#define _VL53L1_PLATFORM_H_

#include <helpers.h>

#define VL53L1__ADDR			0x52	// the I2C chip address
#define VL53L1__USING_XSHUT				// uncomment this line if XSHUT pin of VL35L1X is connected


typedef enum {
    TOF_I2C_ERR_NONE = 0,
    TOF_I2C_ERR_NACK,      // HAL_I2C_ERROR_AF — device didn't ack (likely disconnected/wrong addr)
    TOF_I2C_ERR_BUS,       // HAL_I2C_ERROR_BERR — bus glitch, bad START/STOP
    TOF_I2C_ERR_ARLO,      // arbitration lost (only relevant if multi-master)
    TOF_I2C_ERR_TIMEOUT,   // HAL_TIMEOUT or HAL_I2C_ERROR_TIMEOUT
    TOF_I2C_ERR_BUSY,      // HAL_BUSY — peripheral wedged
    TOF_I2C_ERR_UNKNOWN
} i2c_error_t;

i2c_error_t VL53L1_GetLastI2CError(void);

#define I2C_COMM_TIMEOUT			20   	// ms timeout for the I2C communication

#define VL53L1__IO_ERROR  			-13

/* declarations set by STM software library          */

typedef struct {
	uint32_t dummy;
} VL53L1_Dev_t;

typedef VL53L1_Dev_t *VL53L1_DEV;



/** @brief VL53L1_WriteMulti() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WriteMulti(
		uint16_t 			dev,
		uint16_t      index,
		uint8_t      *pdata,
		uint32_t      count);
/** @brief VL53L1_ReadMulti() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_ReadMulti(
		uint16_t 			dev,
		uint16_t      index,
		uint8_t      *pdata,
		uint32_t      count);
/** @brief VL53L1_WrByte() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WrByte(
		uint16_t dev,
		uint16_t      index,
		uint8_t       data);
/** @brief VL53L1_WrWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WrWord(
		uint16_t dev,
		uint16_t      index,
		uint16_t      data);
/** @brief VL53L1_WrDWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WrDWord(
		uint16_t dev,
		uint16_t      index,
		uint32_t      data);
/** @brief VL53L1_RdByte() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_RdByte(
		uint16_t dev,
		uint16_t      index,
		uint8_t      *pdata);
/** @brief VL53L1_RdWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_RdWord(
		uint16_t dev,
		uint16_t      index,
		uint16_t     *pdata);
/** @brief VL53L1_RdDWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_RdDWord(
		uint16_t dev,
		uint16_t      index,
		uint32_t     *pdata);

/** @brief VL53L1_WaitMs() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WaitMs(
		uint16_t dev,
		int32_t       wait_ms);



#endif
