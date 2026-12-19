/* Host-only tests of real power selection and actual referee RX state transitions. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "device/referee.h"
#include "module/chassis.h"
#include "module/cap.h"
#include "bsp/uart.h"
static uint32_t now_ms;
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef dma;
static DMA_Stream_TypeDef stream;
static USART_TypeDef regs;
static uint8_t *rx;
static uint16_t rx_size, wr;
uint32_t HAL_GetTick(void) {return now_ms;}
UART_HandleTypeDef *BSP_UART_GetHandle(BSP_UART_t which) {return which==BSP_UART_REF?&uart:NULL;}
int8_t BSP_UART_RegisterCallback(BSP_UART_t which,BSP_UART_Callback_t type,void (*cb)(void)) {
    assert(which==BSP_UART_REF && type==BSP_UART_ERROR_CB && cb);return 0;
}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *u,uint8_t *data,uint16_t len) {
    assert(u==&uart);rx=data;rx_size=len;wr=0;stream.NDTR=len;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) {u->RxState=HAL_UART_STATE_READY;return HAL_OK;}
static Referee_t ref;
static Referee_UI_t ui;
static Referee_ForChassis_t ch_ref;
static Referee_ForCap_t cap_ref;
static Chassis_t chassis;
static CAN_Capacitor_t cap;
static CAN_CapOutput_t cap_out;
static float motor_out[4], rpm[4];
static uint8_t status[17]={3,1,100,0,200,0,20,0,100,0,80,0,0,0,0,0,7};
/* Nonzero reserved bytes deliberately differ from actual buffer field. */
static uint8_t power[14]={1,2,3,4,5,6,7,8,20,0,0,0,0,0};
static uint8_t game[11]={0x45};
static void inject(uint16_t cmd,const uint8_t *p,uint16_t len) {
    uint8_t frame[127];uint16_t i;
    frame[0]=0xa5;Ref27_Put16(frame+1,len);frame[3]=1;frame[4]=RefStream_CRC8(frame,4);
    Ref27_Put16(frame+5,cmd);memcpy(frame+7,p,len);Ref27_Put16(frame+7+len,RefStream_CRC16(frame,7+len));
    for(i=0;i<len+9;i++){rx[wr++]=frame[i];if(wr==rx_size)wr=0;}
    stream.NDTR=rx_size-wr;
}
static void poll(void) {now_ms+=5;assert(Referee_Parse(&ref)==DEVICE_OK);}
static void refresh(void) {inject(0x0201,status,sizeof(status));inject(0x0202,power,sizeof(power));poll();}
static void snapshot(void) {Referee_PackChassis(&ch_ref,&ref);Referee_PackCap(&cap_ref,&ref);}
static void expect_power(float expected) {
    unsigned i;float want=expected/480.0f;
    for(i=0;i<4;i++){motor_out[i]=1;rpm[i]=1000;}
    assert(Chassis_PowerLimit(&chassis,&cap,&ch_ref)==CHASSIS_OK);
    for(i=0;i<4;i++)assert(fabsf(motor_out[i]-want)<0.00001f);
    assert(fabsf(Cap_GetPowerLimit(&cap_ref)-expected)<0.00001f);
    Cap_Control(&cap,&cap_ref,&cap_out);
    assert(fabsf(cap_out.power_limit-expected)<0.00001f);
}
int main(void) {
    const CMD_Screen_t screen={1920,1080};unsigned i;
    uart.Instance=&regs;uart.hdmarx=&dma;dma.Instance=&stream;dma.Init.Mode=DMA_CIRCULAR;uart.RxState=HAL_UART_STATE_READY;
    chassis.num_wheel=4;chassis.out=motor_out;chassis.feedback.motor_rpm=rpm;
    cap.cap_feedback.cap_volt=20;cap.cap_feedback.input_volt=24;
    assert(CHASSIS_POWER_MAX_WITHOUT_REF==170.0f);
    expect_power(170); /* before referee task starts: static zero init */
    assert(Referee_Init(&ref,&ui,&screen)==DEVICE_OK && Referee_StartReceiving(&ref)==DEVICE_OK);
    poll();snapshot();assert(ref.ref_status==REF_STATUS_OFFLINE && ch_ref.chassis_power_limit==170 && cap_ref.chassis_power_limit==170);
    expect_power(170);puts("PASS F01 boot without referee, original 170 W for chassis and cap");
    inject(0x0201,status,sizeof(status));poll();snapshot();assert(ch_ref.ref_status==REF_STATUS_RUNNING && cap_ref.ref_status==REF_STATUS_RUNNING);
    expect_power(0);puts("PASS F02 online with only one core packet is not offline fallback");
    inject(0x0202,power,sizeof(power));poll();snapshot();assert(ch_ref.chassis_power_limit==80 && ch_ref.chassis_pwr_buff==20);
    expect_power(40);puts("PASS F03 online 80 W / 20 J existing buffer algorithm, reserved bytes ignored");
    status[16]=5;refresh();snapshot();assert(!ch_ref.chassis_enabled && cap_ref.ref_status==REF_STATUS_RUNNING);
    expect_power(0);puts("PASS F04 online chassis power disabled does not select offline power");
    status[16]=7;status[10]=0;refresh();snapshot();expect_power(0);
    status[10]=80;power[8]=10;refresh();snapshot();expect_power(0);puts("PASS F05 online zero ceiling / low buffer still zero");
    power[8]=60;refresh();snapshot();expect_power(80);puts("PASS F06 online existing ceiling retained");
    for(i=0;i<120;i++){if(i%20==0)inject(0x0001,game,sizeof(game));poll();}
    snapshot();assert(ref.ref_status==REF_STATUS_RUNNING);expect_power(0);
    puts("PASS F07 fresh link but stale core data does not masquerade as offline");
    for(i=0;i<320;i++)poll();snapshot();assert(ref.ref_status==REF_STATUS_OFFLINE);expect_power(170);
    puts("PASS F08 actual RX link timeout restores original offline power, not last online value");
    inject(0x0202,power,sizeof(power));poll();snapshot();expect_power(0);
    inject(0x0201,status,sizeof(status));poll();snapshot();expect_power(80);
    puts("PASS F09 reconnect needs both core packets, then uses actual online limit");
    /* A stopped producer must not turn a stale online snapshot into an offline authorization. */
    now_ms+=REF27_CORE_TIMEOUT_MS+1;expect_power(0);
    puts("PASS F10 stale queued online snapshot retains existing protection");
    Referee_HandleOffline(&ref);snapshot();expect_power(170);
    motor_out[0]=NAN;assert(Chassis_PowerLimit(&chassis,&cap,&ch_ref)==CHASSIS_OK);
    for(i=0;i<4;i++)assert(motor_out[i]==0);
    puts("PASS F11 explicit offline restores limit; existing invalid-number protection remains");
    return 0;
}
