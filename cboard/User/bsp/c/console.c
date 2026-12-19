/* USART6 CLI. DMA receives continuously; IDLE/HT/TC copy to a bounded queue.
 * No printf, RTOS calls or command execution in an interrupt. */
#include "bsp/console.h"
#include "bsp/byte_ring.h"
#include "bsp/uart.h"
#include <cmsis_os2.h>
#include <stdarg.h>
#include <stdio.h>

#define CONSOLE_DMA_SIZE 512u
#define CONSOLE_TX_SIZE 1024u
#define CONSOLE_TX_TIMEOUT_MS 150u
static volatile uint8_t rx_dma[CONSOLE_DMA_SIZE];
static uint8_t tx_dma[CONSOLE_TX_SIZE];
static BSP_ByteRing_t rx_queue;
static BSP_ConsoleStats_t stats;
static uint16_t rx_pos;
static volatile bool rx_active, rx_fault;
static uint32_t read_epoch;
static bool initialized;
static uint32_t Lock(void) {uint32_t p=__get_PRIMASK(); __disable_irq(); return p;}
static void Unlock(uint32_t p) {__set_PRIMASK(p);}
static void Gap(void) {stats.rx_dropped+=rx_queue.used; BSP_ByteRing_Clear(&rx_queue); ++stats.rx_epoch;}
static void RxError(void) {
  /* HAL error callbacks may refer to TX DMA; conservatively restart RX. */
  uint32_t p=Lock(); rx_fault=true; ++stats.rx_errors; Gap(); Unlock(p);
}
static void RxService(void) {
  uint32_t p=Lock(), remain, count, first; uint16_t pos;
  if(!rx_active || rx_fault) {Unlock(p);return;}
  remain=__HAL_DMA_GET_COUNTER(huart6.hdmarx);
  if(remain>CONSOLE_DMA_SIZE) {rx_fault=true;++stats.rx_errors;Gap();Unlock(p);return;}
  pos=(uint16_t)((CONSOLE_DMA_SIZE-remain)%CONSOLE_DMA_SIZE);
  count=(pos+CONSOLE_DMA_SIZE-rx_pos)%CONSOLE_DMA_SIZE;
  stats.rx_bytes+=count;
  if(count>BSP_BYTE_RING_CAPACITY-rx_queue.used) {
    ++stats.rx_overflows; stats.rx_dropped+=count; Gap();
  } else if(count) {
    first=CONSOLE_DMA_SIZE-rx_pos; if(first>count) first=count;
    BSP_ByteRing_Write(&rx_queue,rx_dma+rx_pos,first);
    BSP_ByteRing_Write(&rx_queue,rx_dma,count-first);
  }
  rx_pos=pos; Unlock(p);
}
/* The HAL provides events on IDLE, DMA half/full. Use current NDTR rather
 * than the possibly older event position if pending IRQs arrive out of order. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart,uint16_t size) {
  (void)size;
  if(uart==&huart6) RxService();
}
static int8_t StartRx(void) {
  uint32_t p;
  if(!huart6.hdmarx || huart6.hdmarx->Init.Mode!=DMA_CIRCULAR) return BSP_ERR;
  if(rx_active && !rx_fault && huart6.RxState==HAL_UART_STATE_BUSY_RX) return BSP_OK;
  p=Lock();
  if(rx_active && !rx_fault) {++stats.rx_errors;Gap();}
  rx_active=false;Unlock(p);
  if(HAL_UART_AbortReceive(&huart6)!=HAL_OK) return BSP_ERR;
  p=Lock(); rx_pos=0; rx_fault=false; __HAL_UART_CLEAR_OREFLAG(&huart6);
  if(HAL_UARTEx_ReceiveToIdle_DMA(&huart6,(uint8_t *)rx_dma,CONSOLE_DMA_SIZE)!=HAL_OK) {
    rx_fault=true; ++stats.rx_errors; Gap(); Unlock(p);return BSP_ERR;
  }
  rx_active=true;++stats.rx_restarts;Unlock(p);return BSP_OK;
}
int8_t BSP_Console_Init(void) {
  if(!initialized) {
    if(BSP_UART_RegisterCallback(BSP_UART_CONSOLE,BSP_UART_ERROR_CB,RxError)!=BSP_OK) return BSP_ERR;
    initialized=true;
  }
  return StartRx();
}
int BSP_Console_Read(uint8_t *out) {
  uint32_t p; size_t n;
  if(!out || !initialized) return 0;
  if(StartRx()!=BSP_OK) return 0;
  RxService();
  p=Lock();
  if(read_epoch!=stats.rx_epoch) {read_epoch=stats.rx_epoch;Unlock(p);return -1;}
  n=BSP_ByteRing_Read(&rx_queue,out,1);Unlock(p);return n?1:0;
}
int8_t BSP_Console_Printf(const char *fmt,...) {
  va_list ap; int n; uint32_t start;
  if(!fmt || !initialized) return BSP_ERR;
  /* Single task owns this buffer. Never change it while DMA is active. */
  start=HAL_GetTick();
  while(huart6.gState!=HAL_UART_STATE_READY) {
    if(HAL_GetTick()-start>=CONSOLE_TX_TIMEOUT_MS) {++stats.tx_errors;return BSP_ERR;}
    RxService();osDelay(1);
  }
  va_start(ap,fmt);n=vsnprintf((char *)tx_dma,sizeof(tx_dma),fmt,ap);va_end(ap);
  if(n<0 || (size_t)n>=sizeof(tx_dma)) {++stats.tx_errors;return BSP_ERR;}
  if(n==0) return BSP_OK;
  if(HAL_UART_Transmit_DMA(&huart6,tx_dma,(uint16_t)n)!=HAL_OK) {++stats.tx_errors;return BSP_ERR;}
  start=HAL_GetTick();
  while(huart6.gState!=HAL_UART_STATE_READY) {
    if(HAL_GetTick()-start>=CONSOLE_TX_TIMEOUT_MS) {
      ++stats.tx_errors;(void)HAL_UART_AbortTransmit(&huart6);return BSP_ERR;
    }
    RxService();osDelay(1);
  }
  ++stats.tx_ok;stats.tx_bytes+=(uint32_t)n;return BSP_OK;
}
void BSP_Console_GetStats(BSP_ConsoleStats_t *out) {if(out){uint32_t p=Lock();*out=stats;Unlock(p);}}
