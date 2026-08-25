/*
 * debug_printer.c
 *
 *  Created on: Jul 29, 2026
 *      Author: osama
 */

#include "helpers.h"

#ifdef DEBUG_PRINT
#include "stdarg.h"
#include "stdio.h"
#include "string.h"
extern UART_HandleTypeDef DEBUG_UART_PORT;

void dbg_print(const char *fmt, ...) {
  char buf[128];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (len > 0) {
    HAL_UART_Transmit(&huart5, (uint8_t *)buf,
                      (len < (int)sizeof(buf)) ? len : sizeof(buf) - 1, 10);
  }
}

#endif // DEBUG_PRINT
