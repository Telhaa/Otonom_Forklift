#ifndef TOF_SERIAL_H
#define TOF_SERIAL_H

#include "helpers.h"

#include "tof_types.h"



void send_sensor_range(tof_ctx_t *sensor);

void tof_serial_init(tof_ctx_t *sensors, int sensor_count);


#endif // TOF_SERIAL_H
