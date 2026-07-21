#ifndef COBSR_H
#define COBSR_H

/* COBS/R (Consistent Overhead Byte Stuffing - Reduced) codec.
 * akka_ws/dc_motor_serial_hardware/include/.../cobsr.h ile BIREBIR ayni
 * algoritma - Pi5 tarafiyla interop icin degistirilmemeli. 0x00 hicbir
 * zaman ciktida gecmez, bu yuzden 0x00 cerceve sinirlayici olarak
 * kullanilabilir.                                                        */

#include <stddef.h>
#include <stdint.h>

typedef enum {
  COBSR_ENCODE_OK                  = 0,
  COBSR_ENCODE_NULL_POINTER        = 1,
  COBSR_ENCODE_OUT_BUFFER_OVERFLOW = 2
} cobsr_encode_status;

typedef struct {
  size_t              out_len;
  cobsr_encode_status status;
} cobsr_encode_result;

cobsr_encode_result cobsr_encode(uint8_t *dst_buf, size_t dst_buf_len,
                                  const uint8_t *src, size_t src_len);

typedef enum {
  COBSR_DECODE_OK                  = 0,
  COBSR_DECODE_NULL_POINTER        = 1,
  COBSR_DECODE_OUT_BUFFER_OVERFLOW = 2,
  COBSR_DECODE_ZERO_BYTE_IN_INPUT  = 3
} cobsr_decode_status;

typedef struct {
  size_t              out_len;
  cobsr_decode_status status;
} cobsr_decode_result;

cobsr_decode_result cobsr_decode(uint8_t *dst_buf, size_t dst_buf_len,
                                  const uint8_t *src, size_t src_len);

#endif /* COBSR_H */
