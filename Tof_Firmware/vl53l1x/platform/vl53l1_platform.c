
/*
* This file is part of VL53L1 Platform
*
* Copyright (c) 2016, STMicroelectronics - All Rights Reserved
*
* License terms: BSD 3-clause "New" or "Revised" License.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:
*
* 1. Redistributions of source code must retain the above copyright notice, this
* list of conditions and the following disclaimer.
*
* 2. Redistributions in binary form must reproduce the above copyright notice,
* this list of conditions and the following disclaimer in the documentation
* and/or other materials provided with the distribution.
*
* 3. Neither the name of the copyright holder nor the names of its contributors
* may be used to endorse or promote products derived from this software
* without specific prior written permission.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
* AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
* IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
* FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
* OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*
*
 *	About customization
 *      Author: mauro
 *	rel. 2.00
 *
 *  licensing: https://github.com/maudeve-it/VL53L1X-STM32/blob/main/LICENSE
 *
 *	To install and use this library follow instruction on: https://www.youtube.com/playlist?list=PL6Fwy7aR3zSlArL6TJnSjWSbKmxM5BHnb
 *
*
*/

#include "../../Tof_Firmware/vl53l1x/platform/vl53l1_platform.h"


extern I2C_HandleTypeDef VL53L1__PORT;


// vl53l1_platform.c

static volatile i2c_error_t g_last_i2c_error = TOF_I2C_ERR_NONE;

i2c_error_t VL53L1_GetLastI2CError(void) {
    return g_last_i2c_error;
}

// central helper — every Rd/Wr function routes its status through this
static int8_t VL53L1_HandleI2CStatus(HAL_StatusTypeDef status) {
    if (status == HAL_OK) {
        g_last_i2c_error = TOF_I2C_ERR_NONE;
        return 0;
    }

    if (status == HAL_BUSY) {
        g_last_i2c_error = TOF_I2C_ERR_BUSY;
        return VL53L1__IO_ERROR;
    }
    if (status == HAL_TIMEOUT) {
        g_last_i2c_error = TOF_I2C_ERR_TIMEOUT;
        return VL53L1__IO_ERROR;
    }

    // HAL_ERROR — check the specific I2C error flag(s)
    uint32_t err = HAL_I2C_GetError(&VL53L1__PORT);
    if (err & HAL_I2C_ERROR_AF)        g_last_i2c_error = TOF_I2C_ERR_NACK;
    else if (err & HAL_I2C_ERROR_BERR) g_last_i2c_error = TOF_I2C_ERR_BUS;
    else if (err & HAL_I2C_ERROR_ARLO) g_last_i2c_error = TOF_I2C_ERR_ARLO;
    else                                g_last_i2c_error = TOF_I2C_ERR_UNKNOWN;

    return VL53L1__IO_ERROR;
}


int8_t VL53L1_RdByte(uint16_t dev, uint16_t index, uint8_t *data) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&VL53L1__PORT, dev, index,
                                                  I2C_MEMADD_SIZE_16BIT, data, 1, I2C_COMM_TIMEOUT);
    return VL53L1_HandleI2CStatus(status);
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t index, uint16_t *data) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&VL53L1__PORT, dev, index,
                                                  I2C_MEMADD_SIZE_16BIT, (uint8_t *)data, 2, I2C_COMM_TIMEOUT);
    if (status != HAL_OK) return VL53L1_HandleI2CStatus(status);
    *data = __REVSH(*data);
    return 0;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t index, uint32_t *data) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&VL53L1__PORT, dev, index,
                                                  I2C_MEMADD_SIZE_16BIT, (uint8_t *)data, 4, I2C_COMM_TIMEOUT);
    if (status != HAL_OK) return VL53L1_HandleI2CStatus(status);
    *data = __REV(*data);
    return 0;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t index, uint8_t *pdata, uint32_t count) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&VL53L1__PORT, dev, index,
                                                  I2C_MEMADD_SIZE_16BIT, pdata, count, I2C_COMM_TIMEOUT);
    return VL53L1_HandleI2CStatus(status);
}

int8_t VL53L1_WrByte(uint16_t dev, uint16_t index, uint8_t data) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&VL53L1__PORT, dev, index,
                                                   I2C_MEMADD_SIZE_16BIT, &data, 1, I2C_COMM_TIMEOUT);
    return VL53L1_HandleI2CStatus(status);
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t index, uint16_t data) {
    data = __REVSH(data);
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&VL53L1__PORT, dev, index,
                                                   I2C_MEMADD_SIZE_16BIT, (uint8_t *)&data, 2, I2C_COMM_TIMEOUT);
    return VL53L1_HandleI2CStatus(status);
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t index, uint32_t data) {
    data = __REV(data);
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&VL53L1__PORT, dev, index,
                                                   I2C_MEMADD_SIZE_16BIT, (uint8_t *)&data, 4, I2C_COMM_TIMEOUT);
    return VL53L1_HandleI2CStatus(status);
}

int8_t VL53L1_WriteMulti(uint16_t dev, uint16_t index, uint8_t *pdata, uint32_t count) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&VL53L1__PORT, dev, index,
                                                   I2C_MEMADD_SIZE_16BIT, pdata, count, I2C_COMM_TIMEOUT);
    return VL53L1_HandleI2CStatus(status);
}

int8_t VL53L1_WaitMs(uint16_t dev, int32_t wait_ms)
{
    (void)dev;

    HAL_Delay((uint32_t)wait_ms);

    return 0;
}

