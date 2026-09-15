#ifndef SERIAL_H_
#define SERIAL_H_
#include "motor.h"
#include "stdbool.h"
#include "tof_types.h"

#pragma pack(push, 1)
typedef struct {
  uint8_t motor_id;
  int32_t ticks;
  float omega;
} __attribute__((packed)) motor_packet_t;

typedef struct {
  int32_t ticks;
} __attribute__((packed)) linear_motor_packet_t;

typedef struct {
  uint8_t sensor_id;
  uint16_t range;
  uint16_t mode;
  int16_t calibration;
  uint16_t sample_rate;
  uint32_t error;
} __attribute__((packed)) tof_packet_t;

typedef struct {
	int32_t weight_mg;
} __attribute__((packed)) load_cell_packet_t;

typedef struct {
  float kp;
  float ki;
  bool has_changed;
} pid_settings_t;

typedef struct {
  tof_packet_t tof_packet[SENSOR_COUNT];
  motor_packet_t motor_packet[MOTOR_SAYISI];
  linear_motor_packet_t linear_motor_packet;
  load_cell_packet_t load_cell_packet;
  uint32_t checksum;
} tx_frame_t;

typedef struct {
  tof_settings_t tof_settings;
  motor_packet_t motor_telemetry[MOTOR_SAYISI];
  linear_motor_packet_t linear_motor_telemetry;
  pid_settings_t pid_settings;
  uint8_t mission_state;
  uint32_t checksum;
} rx_frame_t;
#pragma pack(pop)

void serial_init(tof_ctx_t *sensors, int sensor_count);
void send_data_frame(tof_ctx_t *sensors);
#endif // SERIAL_H_
