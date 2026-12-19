#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "bsp/bsp.h"
/* C board silkscreen UART1 = USART6, 115200 8N1. One CLI task owns TX. */
typedef struct {
  uint32_t rx_bytes, rx_dropped, rx_overflows, rx_errors, rx_restarts;
  uint32_t tx_bytes, tx_ok, tx_errors, rx_epoch;
} BSP_ConsoleStats_t;
int8_t BSP_Console_Init(void);
/* 1: byte, 0: no byte, -1: discontinuity (discard partial command). */
int BSP_Console_Read(uint8_t *out);
int8_t BSP_Console_Printf(const char *fmt, ...);
void BSP_Console_GetStats(BSP_ConsoleStats_t *out);
