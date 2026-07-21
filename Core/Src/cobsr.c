#include "cobsr.h"

/* akka_ws/dc_motor_serial_hardware/src/cobsr.c ile birebir ayni algoritma. */

cobsr_encode_result cobsr_encode(uint8_t *dst_buf, size_t dst_buf_len,
                                  const uint8_t *src, size_t src_len)
{
  cobsr_encode_result result = {0, COBSR_ENCODE_OK};

  if (!dst_buf || !src) {
    result.status = COBSR_ENCODE_NULL_POINTER;
    return result;
  }

  const uint8_t *src_end  = src + src_len;
  uint8_t       *dst      = dst_buf;
  uint8_t       *dst_end  = dst_buf + dst_buf_len;
  uint8_t       *code_ptr = dst;
  uint8_t        code     = 1;

  if (dst >= dst_end) {
    result.status = COBSR_ENCODE_OUT_BUFFER_OVERFLOW;
    return result;
  }
  dst++;

  while (src < src_end) {
    if (*src == 0) {
      if (dst >= dst_end) {
        result.status = COBSR_ENCODE_OUT_BUFFER_OVERFLOW;
        result.out_len = (size_t)(dst - dst_buf);
        return result;
      }
      *code_ptr = code;
      code_ptr  = dst++;
      code      = 1;
    } else {
      if (dst >= dst_end) {
        result.status = COBSR_ENCODE_OUT_BUFFER_OVERFLOW;
        result.out_len = (size_t)(dst - dst_buf);
        return result;
      }
      *dst++ = *src;
      code++;
      if (code == 0xFF) {
        *code_ptr = code;
        code_ptr  = dst;
        if (dst >= dst_end) {
          result.status = COBSR_ENCODE_OUT_BUFFER_OVERFLOW;
          result.out_len = (size_t)(dst - dst_buf);
          return result;
        }
        dst++;
        code = 1;
      }
    }
    src++;
  }

  if (code > 1 && dst > dst_buf + 1) {
    uint8_t last_byte = *(dst - 1);
    if (last_byte >= code) {
      *code_ptr = last_byte;
      dst--;
    } else {
      *code_ptr = code;
    }
  } else {
    *code_ptr = code;
  }

  result.out_len = (size_t)(dst - dst_buf);
  return result;
}

cobsr_decode_result cobsr_decode(uint8_t *dst_buf, size_t dst_buf_len,
                                  const uint8_t *src, size_t src_len)
{
  cobsr_decode_result result = {0, COBSR_DECODE_OK};

  if (!dst_buf || !src) {
    result.status = COBSR_DECODE_NULL_POINTER;
    return result;
  }

  const uint8_t *src_end = src + src_len;
  uint8_t       *dst     = dst_buf;
  uint8_t       *dst_end = dst_buf + dst_buf_len;

  while (src < src_end) {
    uint8_t code = *src++;

    if (code == 0) {
      result.status = COBSR_DECODE_ZERO_BYTE_IN_INPUT;
      break;
    }

    uint8_t len = (uint8_t)(code - 1);
    size_t  remaining = (size_t)(src_end - src);

    if (remaining < len) {
      len = (uint8_t)remaining;
    }

    for (uint8_t i = 0; i < len; i++) {
      if (*src == 0) {
        result.status = COBSR_DECODE_ZERO_BYTE_IN_INPUT;
        result.out_len = (size_t)(dst - dst_buf);
        return result;
      }
      if (dst >= dst_end) {
        result.status = COBSR_DECODE_OUT_BUFFER_OVERFLOW;
        result.out_len = (size_t)(dst - dst_buf);
        return result;
      }
      *dst++ = *src++;
    }

    if (src < src_end) {
      if (code < 0xFF) {
        if (dst >= dst_end) {
          result.status = COBSR_DECODE_OUT_BUFFER_OVERFLOW;
          result.out_len = (size_t)(dst - dst_buf);
          return result;
        }
        *dst++ = 0;
      }
    } else {
      if (code < 0xFF) {
        if (dst >= dst_end) {
          result.status = COBSR_DECODE_OUT_BUFFER_OVERFLOW;
          result.out_len = (size_t)(dst - dst_buf);
          return result;
        }
        *dst++ = code;
      }
    }
  }

  result.out_len = (size_t)(dst - dst_buf);
  return result;
}
