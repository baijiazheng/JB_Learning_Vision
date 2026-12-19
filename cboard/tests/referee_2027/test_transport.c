/* Link the real Referee_UIRefresh/PackShoot/Parse code against a simulated HAL.
 * Tests only transport/telemetry. Does not simulate the RTOS or motor outputs. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "device/referee.h"
#include "bsp/uart.h"
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef dma;
static DMA_Stream_TypeDef stream;
static USART_TypeDef regs;
static uint32_t tick_ms;
static uint8_t frame[127],*dma_tx_ptr,*dma_rx_ptr;
static uint16_t frame_len,rx_size,rx_write;
static uint32_t tx_calls,accepted;
static int fail_next;
static void (*err_cb)(void);
uint32_t HAL_GetTick(void) {return tick_ms;}
UART_HandleTypeDef *BSP_UART_GetHandle(BSP_UART_t which) {return which==BSP_UART_REF?&uart:NULL;}
int8_t BSP_UART_RegisterCallback(BSP_UART_t which,BSP_UART_Callback_t type,void (*cb)(void)) {
  assert(which==BSP_UART_REF && type==BSP_UART_ERROR_CB);err_cb=cb;return 0;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u,uint8_t *data,uint16_t len) {
  assert(u==&uart && u->gState==HAL_UART_STATE_READY && len<=127);tx_calls++;
  if(fail_next){fail_next=0;return HAL_ERROR;}
  dma_tx_ptr=data;memcpy(frame,data,len);frame_len=len;accepted++;
  u->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *u,uint8_t *data,uint16_t len) {
  assert(u==&uart);dma_rx_ptr=data;rx_size=len;rx_write=0;stream.NDTR=len;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) {
  u->RxState=HAL_UART_STATE_READY;return HAL_OK;
}
static void complete(void) {uart.gState=HAL_UART_STATE_READY;}
static uint16_t build_rx(uint8_t *buf,uint16_t cmd,const uint8_t *p,uint16_t len) {
  buf[0]=0xa5;Ref27_Put16(buf+1,len);buf[3]=1;buf[4]=RefStream_CRC8(buf,4);
  Ref27_Put16(buf+5,cmd);memcpy(buf+7,p,len);Ref27_Put16(buf+7+len,RefStream_CRC16(buf,7+len));return len+9;
}
static void inject(const uint8_t *p,uint16_t n) {
  unsigned i;assert(dma_rx_ptr && n<rx_size);
  for(i=0;i<n;i++){dma_rx_ptr[rx_write++]=p[i];if(rx_write==rx_size)rx_write=0;}
  stream.NDTR=rx_size-rx_write;
}
int main(void) {
  Referee_t ref={0};Referee_UI_t ui={0};Referee_ForShoot_t telemetry;
  const CMD_Screen_t screen={1920,1080};
  const uint8_t status[17]={3,1,100,0,200,0,20,0,100,0,80,0,0,0,0xc0,0x41,7};
  const uint8_t power[14]={0,0,0,0,0,0,0,0,60,0,30,0,0,0};
  const uint8_t measure[7]={1,1,7,0,0,0xc0,0x41};
  uint8_t incoming[127],status2[17];unsigned i,n;
  uart.Instance=&regs;uart.hdmarx=&dma;dma.Instance=&stream;dma.Init.Mode=DMA_CIRCULAR;
  uart.RxState=HAL_UART_STATE_READY;uart.gState=HAL_UART_STATE_READY;
  assert(Referee_Init(&ref,&ui,&screen)==DEVICE_OK);assert(Referee_StartReceiving(&ref)==DEVICE_OK);
  /* Split input across actual circular-DMA parser calls. */
  n=build_rx(incoming,0x0201,status,17);inject(incoming,8);tick_ms=5;assert(Referee_Parse(&ref)==DEVICE_OK);assert(!ref.data.meta[REF27_STATUS].seen);
  inject(incoming+8,n-8);tick_ms=10;assert(Referee_Parse(&ref)==DEVICE_OK);assert(ref.data.robot_status.robot_id==3);
  n=build_rx(incoming,0x0202,power,14);inject(incoming,n);tick_ms=15;assert(Referee_Parse(&ref)==DEVICE_OK);assert(Ref27_CoreFresh(&ref.data,tick_ms));
  puts("PASS T01 real RX task parser over simulated DMA split chunks");
  /* Repeat packets through ring wrap with 5ms polling. */
  for(i=0;i<30;i++){inject(incoming,n);tick_ms+=5;assert(Referee_Parse(&ref)==DEVICE_OK);}
  assert(ref.data.meta[REF27_POWER].count==31 && !ref.rx_overruns);
  puts("PASS T02 real RX circular buffer wrap");
  Referee_UIRefresh(&ui,&ref);assert(accepted==1 && frame_len==17 && frame[13]==1 && frame[14]==0);
  assert(RefStream_U16(frame+7)==0x0100 && RefStream_U16(frame+9)==3 && RefStream_U16(frame+11)==0x103);
  tick_ms+=100;Referee_UIRefresh(&ui,&ref);assert(accepted==1 && tx_calls==1 && !memcmp(frame,dma_tx_ptr,frame_len));
  complete();Referee_UIRefresh(&ui,&ref);assert(accepted==2 && frame[14]==1);complete();
  tick_ms+=39;Referee_UIRefresh(&ui,&ref);assert(accepted==2);
  tick_ms++;fail_next=1;Referee_UIRefresh(&ui,&ref);assert(accepted==2 && ref.tx_fail==1);
  Referee_UIRefresh(&ui,&ref);assert(accepted==3 && frame[14]==2);complete();
  puts("PASS T03 real UI HAL busy, 40ms pacing, retry of same action and DMA buffer preservation");
  /* Refresh status to continue the full UI cycle. */
  for(i=3;i<=REF27_DASH_LAYER;i++){tick_ms+=40;Ref27_Decode(&ref.data,0x0201,status,17,tick_ms);Referee_UIRefresh(&ui,&ref);assert(frame[14]==i);complete();}
  for(i=0;i<REF27_DASH_ITEMS;i++){
    tick_ms+=40;Ref27_Decode(&ref.data,0x0201,status,17,tick_ms);Ref27_Decode(&ref.data,0x0202,power,14,tick_ms);
    Referee_UIRefresh(&ui,&ref);assert(RefStream_CRC16(frame,frame_len-2)==RefStream_U16(frame+frame_len-2));
    if(i<REF27_DASH_ROWS){assert(frame_len==60 && RefStream_U16(frame+7)==0x0110);assert(frame[13]=='R'&&frame[14]=='2'&&frame[15]=='A'+i);assert((frame[16]&7)==1);}
    else {assert(frame_len==45 && RefStream_U16(frame+7)==0x0102);}
    complete();
  }
  puts("PASS T04 real UI complete dashboard: delete/add, strings, paired graphics and CRC");
  memcpy(status2,status,17);status2[0]=103;tick_ms+=40;Ref27_Decode(&ref.data,0x0201,status2,17,tick_ms);
  Referee_UIRefresh(&ui,&ref);assert(RefStream_U16(frame+11)==0x167 && frame[14]==0);complete();
  n=accepted;tick_ms+=501;Referee_UIRefresh(&ui,&ref);assert(accepted==n && !ui.dashboard.active);
  puts("PASS T05 real UI robot-ID switch and stale status suppresses sends");
  /* Independent telemetry validity, no invention of periodic event values. */
  Ref27_Decode(&ref.data,0x0207,measure,7,tick_ms);Referee_PackShoot(&telemetry,&ref);
  assert(telemetry.shoot_seen && telemetry.shoot_data.bullet_speed==24.0f && !telemetry.status_valid && !telemetry.power_valid);
  Ref27_Invalidate(&ref.data);Referee_PackShoot(&telemetry,&ref);assert(!telemetry.shoot_seen);
  puts("PASS T06 real read-only telemetry distributor and invalidation");
  /* Simulated RX stall/fault clears validity and restarts receiver. */
  tick_ms+=100;assert(Referee_Parse(&ref)==DEVICE_ERR && ref.rx_overruns==1);assert(!ref.data.any_seen);
  assert(err_cb);err_cb();assert(Referee_StartReceiving(&ref)==DEVICE_OK && ref.rx_restarts==2 && ref.rx_errors==1);
  puts("PASS T07 real RX gap discard and UART error restart");
  return 0;
}
