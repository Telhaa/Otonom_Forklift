/*
 * tof_state.h
 *
 *  Created on: Jul 1, 2026
 *      Author: osama
 */

#ifndef TOF_STATE_H_
#define TOF_STATE_H_

#include <helpers.h>
#include "tof_types.h"



void tof_boot_sequence(tof_ctx_t *sensors, int sensor_count);
void tof_state_machine(tof_ctx_t *sensors, int sensor_count);


#endif /* TOF_STATE_H_ */
