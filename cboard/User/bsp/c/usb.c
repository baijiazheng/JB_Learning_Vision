/* USB CDC bench binary transport. IRQ producer, task consumer. No CLI text. */
#include "bsp/usb.h"
#include "bsp/byte_ring.h"
#include "usbd_cdc_if.h"
#include <string.h>
uint8_t usb_rx_buf[BSP_USB_MAX_RX_LEN];
static uint8_t usb_tx_buf[BSP_USB_MAX_TX_LEN];
static BSP_ByteRing_t rx_queue;
static BSP_USB_Stats_t stats;
static bool was_configured;
static uint32_t Lock(void) {uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void Unlock(uint32_t p){__set_PRIMASK(p);}
static void Gap(void){stats.rx_dropped+=rx_queue.used;BSP_ByteRing_Clear(&rx_queue);++stats.epoch;}
static bool Connected(void){
  bool configured=CDC_IsConfigured_FS();
  if(was_configured && !configured) Gap();
  was_configured=configured;stats.configured=configured;return configured;
}
void BSP_USB_OnInit(void){uint32_t p=Lock();Gap();was_configured=false;stats.configured=false;Unlock(p);}
void BSP_USB_OnLinkBreak(void){uint32_t p=Lock();Gap();was_configured=false;stats.configured=false;Unlock(p);}
void BSP_USB_OnRx(const uint8_t *data,uint32_t len){
  uint32_t p=Lock();
  if(!data || len>BSP_USB_MAX_RX_LEN){++stats.rx_errors;Gap();Unlock(p);return;}
  if(!Connected()){stats.rx_dropped+=len;Unlock(p);return;}
  ++stats.rx_packets;stats.rx_bytes+=len;
  if(!BSP_ByteRing_Write(&rx_queue,data,len)){++stats.rx_overflows;stats.rx_dropped+=len;Gap();}
  Unlock(p);
}
void BSP_USB_OnRxError(void){uint32_t p=Lock();++stats.rx_errors;Gap();Unlock(p);}
void BSP_USB_OnTxComplete(void){uint32_t p=Lock();++stats.tx_complete;Unlock(p);}
size_t BSP_USB_Read(uint8_t *data,size_t cap,uint32_t *epoch){
  uint32_t p=Lock();size_t n=0;
  if(Connected()) {CDC_ServiceRx_FS(); n=BSP_ByteRing_Read(&rx_queue,data,cap);}
  if(epoch) *epoch=stats.epoch;
  Unlock(p);return n;
}
int8_t BSP_USB_TryWrite(const uint8_t *data,size_t len){
  uint32_t p;uint8_t status;
  if(!data || !len || len>sizeof(usb_tx_buf)) return BSP_ERR;
  p=Lock();
  if(!Connected()){Unlock(p);return BSP_ERR_NO_DEV;}
  if(!CDC_TxReady_FS()){++stats.tx_busy;Unlock(p);return BSP_ERR;}
  memcpy(usb_tx_buf,data,len);
  status=CDC_Transmit_FS(usb_tx_buf,(uint16_t)len);
  if(status==USBD_OK){++stats.tx_ok;stats.tx_bytes+=(uint32_t)len;}
  else if(status==USBD_BUSY) ++stats.tx_busy;
  else ++stats.tx_errors;
  Unlock(p);return status==USBD_OK?BSP_OK:BSP_ERR;
}
void BSP_USB_GetStats(BSP_USB_Stats_t *out){if(out){uint32_t p=Lock();Connected();*out=stats;Unlock(p);}}
