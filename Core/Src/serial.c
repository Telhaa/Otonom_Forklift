#include "serial.h"
#include "cobsr.h"
#include <helpers.h>

#include "debug_printer.h"
#include "enkoder.h"
#include "linear_motor.h"
#include "motor.h"
#include "pid.h"
#include "tof_types.h"
#include "hx711.h"
#include "led.h"

extern UART_HandleTypeDef VL53L1X_UART_PORT;
extern CRC_HandleTypeDef CRC_PORT;
extern UART_HandleTypeDef DEBUG_UART_PORT;
#define UART_TX_BUF_SIZE 256
#define RX_FRAME_MAX 256
#define BUZZER_TOGGLE_MS 500

static uint8_t frame_buf[RX_FRAME_MAX];
static uint16_t frame_len = 0;
static uint8_t rx_byte; // single-byte landing zone for HAL_UART_Receive_IT

static volatile bool uart_ready = true;
static uint8_t tx_buf[UART_TX_BUF_SIZE];

static tof_ctx_t *sensors_ = NULL;
static int sensor_count_ = 0;

static uint32_t buzzer_last_toggle = 0;
static uint8_t buzzer_state = 0;

static const uint8_t motor_ids[MOTOR_SAYISI] = {MOT1, MOT2};

static void serial_parse_frame(uint8_t *encoded, uint16_t encoded_len) {

  uint8_t decoded[sizeof(rx_frame_t) + 1];
  cobsr_decode_result res =
      cobsr_decode(decoded, sizeof(decoded), encoded, encoded_len);

  if (res.out_len != sizeof(rx_frame_t)) {
    return; // reject malformed/partial frame
  }

  rx_frame_t frame;
  memcpy(&frame, decoded, sizeof(frame));

  uint32_t expected_checksum = HAL_CRC_Calculate(
      &CRC_PORT, (uint32_t *)&frame,
      (sizeof(frame) - sizeof(frame.checksum)) / sizeof(uint32_t));

  if (frame.checksum != expected_checksum) {
    return; // corrupted frame, drop it
  }

  for (int i = 0; i < sensor_count_; i++) {
    if (sensors_[i].settings.sensor_id == frame.tof_settings.sensor_id) {
      if (!frame.tof_settings.has_changed)
        continue;

      frame.tof_settings.sample_rate =
          1000 / frame.tof_settings.sample_rate; // convert hz to ms
      sensors_[i].settings = frame.tof_settings;
      sensors_[i].pending_settings = true;
    }
  }

  for (int i = 0; i < MOTOR_SAYISI; i++) {
    if (frame.pid_settings.has_changed) {
      Pid_Kazanc(frame.pid_settings.kp, frame.pid_settings.ki);
    }
  }

  /* Gelen alan bir HIZ HEDEFIDIR (tik/s), duty degil. Dizi sirasi motoru
   belirler: 0 = MOT1, 1 = MOT2. Sinir kontrolu Pid_Hedef'in icinde.   */

  for (int i = 0; i < MOTOR_SAYISI; i++) {
    Pid_Hedef(frame.motor_telemetry[i].motor_id,
              frame.motor_telemetry[i]
                  .ticks); // ros'dan stm32'ye aldigimiz tik/s verisi
  }

  if ((frame.motor_telemetry[0].ticks < 0 &&
       frame.motor_telemetry[1].ticks < 0) ||
      (LM_IsDriving() == 1)) {
    uint32_t now = HAL_GetTick();
    if (now - buzzer_last_toggle >= BUZZER_TOGGLE_MS) {
      buzzer_last_toggle = now;
      buzzer_state = !buzzer_state;
      HAL_GPIO_WritePin(BUZZER_PIN_GPIO_Port, BUZZER_PIN_Pin,
                        buzzer_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
  } else {
    HAL_GPIO_WritePin(BUZZER_PIN_GPIO_Port, BUZZER_PIN_Pin, GPIO_PIN_RESET);
    buzzer_state = 0;
    buzzer_last_toggle = HAL_GetTick();
  }

  LM_SetGoal(frame.linear_motor_telemetry.ticks);
  update_state(frame.mission_state);
}

static void send_frame(UART_HandleTypeDef *instance, uint8_t *buf,
                       uint16_t len) {
  HAL_UART_Transmit_IT(instance, buf, len);
}

void send_data_frame(tof_ctx_t *sensors) {
  if (!uart_ready)
    return;

  uart_ready = false;

  tx_frame_t frame = {0};
  for (int i = 0; i < sensor_count_; i++) {
    frame.tof_packet[i].sensor_id = sensors[i].settings.sensor_id;
    frame.tof_packet[i].range = sensors[i].last_range;
    frame.tof_packet[i].error = sensors[i].last_i2c_error;
    frame.tof_packet[i].mode = sensors[i].settings.mode;
    frame.tof_packet[i].sample_rate = sensors[i].settings.sample_rate;
    frame.tof_packet[i].calibration = sensors[i].settings.calibration;
  }

  for (int i = 0; i < MOTOR_SAYISI; i++) {
    frame.motor_packet[i].motor_id = motor_ids[i];
    frame.motor_packet[i].ticks = Enkoder_Tik(motor_ids[i]);
    frame.motor_packet[i].omega = Enkoder_TikS(motor_ids[i]);
  }

  frame.linear_motor_packet.ticks = LM_GetTicks();

  frame.load_cell_packet.weight_mg = HX711_GetWeight();

  frame.checksum = HAL_CRC_Calculate(&CRC_PORT, (uint32_t *)&frame,
                                     (sizeof(frame) - sizeof(frame.checksum)) /
                                         sizeof(uint32_t));

  cobsr_encode_result res =
      cobsr_encode(tx_buf, sizeof(tx_buf), &frame, sizeof(frame));

  if (res.status != COBSR_ENCODE_OK) {
    uart_ready = true; // don't leave it stuck false on encode failure
    return;
  }

  tx_buf[res.out_len] = 0x00;
  send_frame(&VL53L1X_UART_PORT, tx_buf, res.out_len + 1);
}

void serial_init(tof_ctx_t *sensors, int sensor_count) {
  sensors_ = sensors;
  sensor_count_ = sensor_count;
  HAL_UART_Receive_IT(&VL53L1X_UART_PORT, &rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart != &VL53L1X_UART_PORT)
    return;

  if (rx_byte == 0x00) { // COBS-R delimiter
    if (frame_len > 0) {
      serial_parse_frame(frame_buf, frame_len);
    }
    frame_len = 0;
  } else {
    if (frame_len < RX_FRAME_MAX) {
      frame_buf[frame_len++] = rx_byte;
    } else {
      frame_len = 0; // overflow — malformed, drop frame
    }
  }

  HAL_UART_Receive_IT(&VL53L1X_UART_PORT, &rx_byte,
                      1); // re-arm immediately, still first priority
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart == &VL53L1X_UART_PORT) {
    uart_ready = true;
  }

  if (huart == &DEBUG_UART_PORT) {
  }
}
