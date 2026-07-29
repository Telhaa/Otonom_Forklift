/*
 * debug_printer.h
 *
 *  Created on: Jul 29, 2026
 *      Author: osama
 */

#ifndef INC_DEBUG_PRINTER_H_
#define INC_DEBUG_PRINTER_H_


#ifdef DEBUG_PRINT
#include "stdio.h"
#include "string.h"
#include "stdarg.h"
#include "helpers.h"
void dbg_print(const char *fmt, ...);
#endif // DEBUG_PRINT
#endif /* INC_DEBUG_PRINTER_H_ */
