/* Real console.c, usb.c, usbd_cdc_if.c and ai.c, simulated HAL and USB core.
 * No motor commands are constructed or executed. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp/uart.h"
#include "bsp/console.h"
#include "bsp/console_line.h"
#include "bsp/byte_ring.h"
#include "bsp/usb.h"
#include "usbd_cdc_if.h"
#include "device/ai.h"
#include "device/ai_usb_probe.h"
#include "device/ai_pose_telemetry.h"

UART_HandleTypeDef huart6;
static DMA_HandleTypeDef dma;
static DMA_Stream_TypeDef stream;
static USART_TypeDef regs;
static uint32_t tick;
static uint8_t *uart_rx,*uart_tx;
static uint16_t uart_rx_len,uart_pos,uart_tx_len;
static uint32_t uart_tx_calls,uart_abort_calls;
static bool stuck_tx, fail_rx;
static void (*rx_error)(void);
uint32_t HAL_GetTick(void){return tick;}
int8_t BSP_UART_RegisterCallback(BSP_UART_t which,BSP_UART_Callback_t type,void (*cb)(void)){
  assert(which==BSP_UART_CONSOLE && type==BSP_UART_ERROR_CB);rx_error=cb;return BSP_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u){u->RxState=HAL_UART_STATE_READY;return HAL_OK;}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t len){
  assert(u==&huart6 && len==512);
  if(fail_rx){fail_rx=false;return HAL_ERROR;}
  uart_rx=p;uart_rx_len=len;uart_pos=0;stream.NDTR=len;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){
  assert(u==&huart6 && u->gState==HAL_UART_STATE_READY && n<=1024);uart_tx=p;uart_tx_len=n;uart_tx_calls++;
  u->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *u){++uart_abort_calls;u->gState=HAL_UART_STATE_READY;return HAL_OK;}
osStatus_t osDelay(uint32_t n){tick+=n;if(!stuck_tx)huart6.gState=HAL_UART_STATE_READY;return osOK;}
static void uart_in(const uint8_t *p,size_t n,bool idle){
  size_t i;
  for(i=0;i<n;i++){
    uart_rx[uart_pos++]=p[i];
    if(uart_pos==uart_rx_len)uart_pos=0;
    stream.NDTR=uart_rx_len-uart_pos;
    if(uart_pos==0 || uart_pos==uart_rx_len/2)HAL_UARTEx_RxEventCallback(&huart6,uart_pos?uart_pos:uart_rx_len);
  }
  if(idle)HAL_UARTEx_RxEventCallback(&huart6,uart_pos);
}
USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static unsigned usb_rearm,usb_tx_calls;
static bool usb_rearm_fail;
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *p,uint8_t *data){assert(p==&hUsbDeviceFS);cdc.RxBuffer=data;return USBD_OK;}
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *p,uint8_t *data,uint32_t n){assert(p==&hUsbDeviceFS);cdc.TxBuffer=data;cdc.TxLength=n;return USBD_OK;}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *p){assert(p==&hUsbDeviceFS);usb_rearm++;return usb_rearm_fail?USBD_FAIL:USBD_OK;}
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *p){assert(p==&hUsbDeviceFS && !cdc.TxState);++usb_tx_calls;cdc.TxState=1;return USBD_OK;}
static void usb_open(void){memset(&cdc,0,sizeof(cdc));hUsbDeviceFS.pClassData=&cdc;hUsbDeviceFS.dev_state=USBD_STATE_ADDRESSED;assert(USBD_Interface_fops_FS.Init()==USBD_OK);hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;}
static void usb_close(void){hUsbDeviceFS.dev_state=USBD_STATE_DEFAULT;assert(USBD_Interface_fops_FS.DeInit()==USBD_OK);hUsbDeviceFS.pClassData=NULL;}
static void usb_in(const uint8_t *p,uint32_t n){assert(n<=64 && cdc.RxBuffer);memcpy(cdc.RxBuffer,p,n);assert(USBD_Interface_fops_FS.Receive(cdc.RxBuffer,&n)==USBD_OK);}
static void usb_complete(void){cdc.TxState=0;assert(USBD_Interface_fops_FS.TransmitCplt(cdc.TxBuffer,&cdc.TxLength,1)==USBD_OK);}
int main(void){
  ConsoleLine_t line={0};BSP_ConsoleStats_t cs;BSP_USB_Stats_t us;AI_t ai;AI_LinkStats_t as;
  uint8_t b,buf[1024],out[1024],pkt[sizeof(Protocol_DownPackage_t)],snap[128];
  uint32_t e,e0;size_t i,n;unsigned r;
  const char *s="help\r\nstats\n";unsigned ready=0;
  for(i=0;s[i];i++)if(ConsoleLine_Feed(&line,(uint8_t)s[i])==CONSOLE_LINE_READY){assert(!strcmp(line.text,ready?"stats":"help"));++ready;ConsoleLine_Clear(&line);}assert(ready==2);
  puts("PASS P01 line editor: pasted commands and CRLF");
  s="helx\bp";for(i=0;s[i];i++)ConsoleLine_Feed(&line,(uint8_t)s[i]);assert(ConsoleLine_Feed(&line,'\r')==CONSOLE_LINE_READY&&!strcmp(line.text,"help"));ConsoleLine_Clear(&line);
  for(i=0;i<63;i++)assert(ConsoleLine_Feed(&line,'x')==CONSOLE_LINE_ECHO);assert(ConsoleLine_Feed(&line,'\n')==CONSOLE_LINE_READY && line.text[63]==0);ConsoleLine_Clear(&line);
  for(i=0;i<64;i++)ConsoleLine_Feed(&line,'x');assert(ConsoleLine_Feed(&line,'\n')==CONSOLE_LINE_REJECT);
  ConsoleLine_Feed(&line,'c');ConsoleLine_Gap(&line);ConsoleLine_Feed(&line,'x');assert(ConsoleLine_Feed(&line,'\n')==CONSOLE_LINE_REJECT);
  ConsoleLine_Feed(&line,0);assert(ConsoleLine_Feed(&line,'\r')==CONSOLE_LINE_REJECT);
  puts("PASS P02 backspace, 63-char limit, overflow, invalid byte and RX gap reject");
  huart6.Instance=&regs;huart6.hdmarx=&dma;dma.Instance=&stream;dma.Init.Mode=DMA_CIRCULAR;huart6.gState=huart6.RxState=HAL_UART_STATE_READY;
  assert(BSP_Console_Init()==BSP_OK);s="help\r\nstats\n";uart_in((const uint8_t*)s,strlen(s),true);
  for(i=0;s[i];i++){assert(BSP_Console_Read(&b)==1 && b==(uint8_t)s[i]);}assert(!BSP_Console_Read(&b));
  puts("PASS P03 real USART6 console DMA IDLE / entire pasted input");
  for(i=0;i<sizeof(buf);i++)buf[i]=(uint8_t)i;
  uart_in(buf,800,false); /* crosses ring boundary and half/full events */
  for(i=0;i<800;i++){assert(BSP_Console_Read(&b)==1&&b==buf[i]);}assert(!BSP_Console_Read(&b));
  puts("PASS P04 circular DMA wrap / duplicate idle events / ordered queue read");
  uart_in(buf,1024,true);uart_in(buf,1,true);assert(BSP_Console_Read(&b)==-1);assert(!BSP_Console_Read(&b));BSP_Console_GetStats(&cs);assert(cs.rx_overflows==1&&cs.rx_dropped>=1025);
  uart_in((const uint8_t*)"ab",2,true);rx_error();fail_rx=true;assert(BSP_Console_Read(&b)==0);assert(BSP_Console_Read(&b)==-1);assert(!BSP_Console_Read(&b));uart_in((const uint8_t*)"z",1,true);assert(BSP_Console_Read(&b)==1&&b=='z');
  puts("PASS P05 overflow and UART error: discontinuity, restart failure, recovery");
  assert(BSP_Console_Printf("%s","100% done")==BSP_OK&&uart_tx_len==9&&!memcmp(uart_tx,"100% done",9));
  memset(buf,'a',1023);buf[1023]=0;assert(BSP_Console_Printf("%s",buf)==BSP_OK&&uart_tx_len==1023);
  stuck_tx=true;assert(BSP_Console_Printf("stalled")==BSP_ERR&&uart_abort_calls==1);stuck_tx=false;assert(BSP_Console_Printf("again")==BSP_OK);
  assert(uart_tx_calls==4);BSP_Console_GetStats(&cs);assert(cs.tx_errors==1&&cs.tx_ok==3);
  puts("PASS P06 console TX length, literal percent, timeout and recovery");
  assert(!CDC_IsConfigured_FS()&&BSP_USB_TryWrite(buf,1)==BSP_ERR_NO_DEV);
  usb_open();assert(CDC_IsConfigured_FS()&&cdc.RxBuffer==usb_rx_buf);
  r=usb_rearm;usb_in(buf,64);usb_in(buf+64,19);assert(usb_rearm==r+2);assert(BSP_USB_Read(out,sizeof(out),&e)==83&&!memcmp(buf,out,83));
  puts("PASS P07 real USB CDC callbacks: actual packet lengths and immediate rearm");
  /* USB line coding GET/SET is metadata only. */
  {uint8_t lc[7],set[7]={0x00,0x4b,0,0,0,0,8};assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,lc,7)==USBD_OK&&lc[1]==0xc2);USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING,set,7);USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,lc,7);assert(!memcmp(lc,set,7));}
  puts("PASS P08 CDC line coding metadata read/write");
  for(i=0;i<16;i++)usb_in(buf+i*64,64);usb_in(buf,1);assert(!BSP_USB_Read(out,sizeof(out),&e0)&&e0!=e);BSP_USB_GetStats(&us);assert(us.rx_overflows==1&&us.rx_dropped>=1025);
  usb_in(buf,64);assert(BSP_USB_Read(out,17,&e)==17&&!memcmp(buf,out,17));usb_in(buf+64,16);assert(BSP_USB_Read(out,sizeof(out),&e)==63&&!memcmp(out,buf+17,63));
  puts("PASS P09 USB RX queue overflow and recovery, partial read");
  assert(BSP_USB_TryWrite(buf,40)==BSP_OK);memcpy(snap,cdc.TxBuffer,40);memset(buf,0xff,40);assert(BSP_USB_TryWrite(buf,40)==BSP_ERR&&!memcmp(snap,cdc.TxBuffer,40));usb_complete();assert(BSP_USB_TryWrite(buf,40)==BSP_OK);usb_complete();
  BSP_USB_GetStats(&us);assert(us.tx_ok==2&&us.tx_complete==2&&us.tx_busy==1&&usb_tx_calls==2);
  puts("PASS P10 USB TX busy never overwrites in-flight buffer; completion tracked");
  usb_in(buf,7);usb_close();assert(BSP_USB_Read(out,sizeof(out),&e0)==0&&e0!=e);assert(BSP_USB_TryWrite(buf,7)==BSP_ERR_NO_DEV);usb_open();assert(!BSP_USB_Read(out,sizeof(out),&e));
  usb_in(buf,5);BSP_USB_OnLinkBreak();hUsbDeviceFS.dev_state=USBD_STATE_SUSPENDED;assert(!BSP_USB_Read(out,sizeof(out),&e0)&&e0!=e);hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;usb_in(buf,6);assert(BSP_USB_Read(out,sizeof(out),&e)==6);
  puts("PASS P11 disconnect, reconnect and suspend invalidate old queued bytes");
  usb_rearm_fail=true;usb_in(buf,6);usb_rearm_fail=false;r=usb_rearm;assert(!BSP_USB_Read(out,sizeof(out),&e0)&&e0!=e&&usb_rearm==r+1);BSP_USB_GetStats(&us);assert(us.rx_errors==1);
  puts("PASS P12 CDC rearm failure detected, partial RX invalidated, retry from task");
  /* Generic, zero-valued legacy packet used only as a diagnostic fixture. */
  memset(pkt,0,sizeof(pkt));{uint16_t crc=CRC16_Calc(pkt,sizeof(pkt)-2,CRC16_INIT);pkt[sizeof(pkt)-2]=(uint8_t)crc;pkt[sizeof(pkt)-1]=(uint8_t)(crc>>8);}
  assert(AI_Init(&ai)==DEVICE_OK);usb_in(pkt,8);AI_PollUSB(&ai);assert(!ai.ai_online);usb_in(pkt+8,sizeof(pkt)-8);AI_PollUSB(&ai);assert(ai.ai_online);AI_GetLinkStats(&as);assert(as.valid_frames==1);
  memcpy(buf,pkt,sizeof(pkt));memcpy(buf+sizeof(pkt),pkt,sizeof(pkt));usb_in(buf,2*sizeof(pkt));AI_PollUSB(&ai);AI_GetLinkStats(&as);assert(as.valid_frames==3);
  puts("PASS P13 legacy packet diagnostics through actual USB BSP: split and concatenated");
  buf[0]=0x55;memcpy(buf+1,pkt,sizeof(pkt));usb_in(buf,sizeof(pkt)+1);AI_PollUSB(&ai);AI_GetLinkStats(&as);assert(as.valid_frames==4&&as.crc_rejects>0);
  tick+=301;AI_PollUSB(&ai);assert(!ai.ai_online);usb_in(pkt,10);AI_PollUSB(&ai);tick+=101;usb_in(pkt+10,sizeof(pkt)-10);AI_PollUSB(&ai);assert(!ai.ai_online);usb_close();AI_PollUSB(&ai);assert(!ai.ai_online);usb_open();usb_in(pkt,sizeof(pkt));AI_PollUSB(&ai);assert(ai.ai_online);
  puts("PASS P14 diagnostic CRC rejection, partial timeout, recent validity and reconnect");
  /* Communication format is unchanged; neutral bench notices only. */
  {AHRS_Quaternion_t quat={1,0,0,0};assert(AI_PackMCU(&ai,&quat)==DEVICE_OK);assert(AI_StartSend(&ai,false)==DEVICE_OK);n=cdc.TxLength;assert(n==sizeof(AI_UpPackageMCU_t)&&cdc.TxBuffer[0]==AI_ID_MCU&&CRC16_Verify(cdc.TxBuffer+1,n-1));assert(ai.to_host.mcu.package.data.notice==0);usb_complete();}
  puts("PASS P15 original MCU telemetry size/ID/CRC over USB, neutral bench notice");
  /* Pose telemetry is a separate, read-only format. */
  {
    AI_PoseSample_t pose={0x12345678u,0x9abcdef0u,{1,0,0,0},{0.5f,-0.25f,0.125f},{1.25f,-2.5f,3.75f}};
    static const uint8_t expected[]={0x52,0x4d,0x49,0x4d,0x01,0x30,0x78,0x56,0x34,0x12,0xf0,0xde,0xbc,0x9a,0x00,0x00,0x80,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3f,0x00,0x00,0x80,0xbe,0x00,0x00,0x00,0x3e,0x00,0x00,0xa0,0x3f,0x00,0x00,0x20,0xc0,0x00,0x00,0x70,0x40,0x48,0x80};
    uint8_t frame[AI_POSE_FRAME_LEN];
    assert(sizeof(expected)==AI_POSE_FRAME_LEN);
    assert(AI_PoseEncode(frame,&pose)&&!memcmp(frame,expected,sizeof(frame)));
    assert(CRC16_Verify(frame,sizeof(frame)));
    puts("PASS P16 pose packet offsets/IEEE754/LE fields match independent Python golden vector");
    pose.quat.q0=0;assert(!AI_PoseEncode(frame,&pose));pose.quat.q0=1;
    pose.gyro.y=NAN;assert(!AI_PoseEncode(frame,&pose));pose.gyro.y=-2.5f;
    pose.eulr.yaw=INFINITY;assert(!AI_PoseEncode(frame,&pose));pose.eulr.yaw=0.5f;
    assert(!AI_PoseEncode(NULL,&pose)&&!AI_PoseEncode(frame,NULL));
    puts("PASS P17 invalid/nonfinite pose rejected; null arguments safe");
    assert(AI_SendPose(&pose)==DEVICE_OK&&cdc.TxLength==sizeof(expected)&&!memcmp(cdc.TxBuffer,expected,sizeof(expected)));
    pose.sample_seq++;assert(AI_SendPose(&pose)!=DEVICE_OK&&!memcmp(cdc.TxBuffer,expected,sizeof(expected)));
    usb_complete();assert(AI_SendPose(&pose)==DEVICE_OK&&cdc.TxBuffer[6]==0x79);usb_complete();
    puts("PASS P18 real USB TX pose packet, busy protection and next sample");
    usb_close();assert(AI_SendPose(&pose)!=DEVICE_OK);usb_open();assert(AI_SendPose(&pose)==DEVICE_OK);usb_complete();
    puts("PASS P19 pose USB disconnect/reconnect; no control commands");
  }
  return 0;
}
