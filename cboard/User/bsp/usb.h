#pragma once
#ifdef __cplusplus
extern "C" {
#endif
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp/bsp.h"
#define BSP_USB_MAX_RX_LEN 64u /* One full-speed OUT packet, not the stream. */
#define BSP_USB_MAX_TX_LEN 128u
/* USB CDC binary byte stream for bench communication, no CLI. */
typedef struct {
  uint32_t rx_bytes, rx_packets, rx_overflows, rx_dropped, rx_errors;
  uint32_t tx_bytes, tx_ok, tx_busy, tx_errors, tx_complete, epoch;
  bool configured;
} BSP_USB_Stats_t;
extern uint8_t usb_rx_buf[BSP_USB_MAX_RX_LEN];
void BSP_USB_OnInit(void);
void BSP_USB_OnLinkBreak(void);
void BSP_USB_OnRx(const uint8_t *data,uint32_t len);
void BSP_USB_OnRxError(void);
void BSP_USB_OnTxComplete(void);
/* Stream epoch changes on disconnect, overflow or RX failure. */
size_t BSP_USB_Read(uint8_t *data,size_t cap,uint32_t *epoch);
int8_t BSP_USB_TryWrite(const uint8_t *data,size_t len);
void BSP_USB_GetStats(BSP_USB_Stats_t *out);
#ifdef __cplusplus
}
#endif
