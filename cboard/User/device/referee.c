/* RM2027 V1.0.0 common serial link. USART1, 115200 8N1.
 * DMA is circular; the referee task consumes bytes every 5 ms.
 * Do not parse data in an ISR. Unknown command IDs are skipped by wire length.
 */
#include "referee.h"
#include "referee_ui_2027.h"
#include <string.h>
#include <math.h>
#include "bsp/uart.h"

#define REF_RX_RING_SIZE 512u
#define REF_RX_MAX_GAP_MS 30u /* < 44 ms to fill this ring at 115200 8N1 */
#define REF_PARTIAL_TIMEOUT_MS 100u
#define REF_UI_TX_INTERVAL_MS REF27_DASH_TX_MS /* 25 Hz */

static volatile uint8_t rxbuf[REF_RX_RING_SIZE];
static uint8_t rxchunk[REF_RX_RING_SIZE];
static uint16_t rx_read;
static uint32_t last_poll_ms;
static volatile bool rx_fault;
static bool rx_active;
static bool inited;
static uint8_t txbuf[REF27_MAX_COMMON_FRAME];
static uint8_t tx_seq;
static uint32_t last_tx_ms;
static bool tx_started;

static void Referee_ErrorCallback(void) { rx_fault = true; }
int8_t Referee_Init(Referee_t *ref, Referee_UI_t *ui, const CMD_Screen_t *screen) {
  if (!ref || !ui || !screen) return DEVICE_ERR_NULL;
  if (inited) return DEVICE_ERR_INITED;
  memset(ref,0,sizeof(*ref));
  memset(ui,0,sizeof(*ui));
  ui->screen=screen;
  if (BSP_UART_RegisterCallback(BSP_UART_REF,BSP_UART_ERROR_CB,
                                Referee_ErrorCallback)!=0) return DEVICE_ERR;
  inited=true;
  return DEVICE_OK;
}
int8_t Referee_Restart(void) { rx_fault=true; return DEVICE_OK; }

void Referee_HandleOffline(Referee_t *ref) {
  ref->ref_status=REF_STATUS_OFFLINE;
  Ref27_Invalidate(&ref->data);
  RefStream_ResetPartial(&ref->stream);
}

int8_t Referee_StartReceiving(Referee_t *ref) {
  UART_HandleTypeDef *uart=BSP_UART_GetHandle(BSP_UART_REF);
  if (!inited || !uart || !uart->hdmarx) return DEVICE_ERR;
  if (rx_active && !rx_fault && uart->RxState==HAL_UART_STATE_BUSY_RX) return DEVICE_OK;
  if (rx_active || rx_fault) {
    Referee_HandleOffline(ref);
    ref->rx_errors++;
    rx_active=false;
    if (HAL_UART_AbortReceive(uart)!=HAL_OK) {rx_fault=true; return DEVICE_ERR;}
  }
  rx_fault=false;
  __HAL_UART_CLEAR_OREFLAG(uart);
  /* Reject an accidentally regenerated DMA_NORMAL configuration. */
  if (uart->hdmarx->Init.Mode!=DMA_CIRCULAR) return DEVICE_ERR;
  rx_read=0;
  last_poll_ms=HAL_GetTick();
  if (HAL_UART_Receive_DMA(uart,(uint8_t *)rxbuf,REF_RX_RING_SIZE)!=HAL_OK) {
    rx_fault=true; return DEVICE_ERR;
  }
  rx_active=true;
  ref->rx_restarts++;
  return DEVICE_OK;
}

static void Referee_OnFrame(void *context,uint16_t cmd,uint8_t seq,
                            const uint8_t *payload,uint16_t len) {
  Referee_t *ref=(Referee_t *)context;
  (void)seq;
  ref->last_cmd=cmd;
  ref->last_length=len;
  Ref27_Decode(&ref->data,cmd,payload,len,HAL_GetTick());
}

int8_t Referee_Parse(Referee_t *ref) {
  UART_HandleTypeDef *uart=BSP_UART_GetHandle(BSP_UART_REF);
  uint32_t now=HAL_GetTick(), elapsed=now-last_poll_ms;
  uint32_t count, delta, copied=0;
  uint16_t pos;
  if (!rx_active || rx_fault) {Referee_HandleOffline(ref); return DEVICE_ERR;}
  count=__HAL_DMA_GET_COUNTER(uart->hdmarx);
  if (count>REF_RX_RING_SIZE) {rx_fault=true; Referee_HandleOffline(ref); return DEVICE_ERR;}
  pos=(uint16_t)((REF_RX_RING_SIZE-count)%REF_RX_RING_SIZE);
  if (elapsed>REF_RX_MAX_GAP_MS) {
    /* A full unseen wrap is possible after long task stalls. Discard rather
       than accepting stale or overwritten data as a fresh packet. */
    ref->rx_overruns++;
    rx_read=pos; last_poll_ms=now;
    Referee_HandleOffline(ref);
    return DEVICE_ERR;
  }
  delta=(pos+REF_RX_RING_SIZE-rx_read)%REF_RX_RING_SIZE;
  if (ref->stream.used && now-ref->last_rx_ms>REF_PARTIAL_TIMEOUT_MS)
    RefStream_ResetPartial(&ref->stream);
  while(copied<delta) {
    rxchunk[copied++]=rxbuf[rx_read];
    rx_read=(uint16_t)((rx_read+1u)%REF_RX_RING_SIZE);
  }
  if (rx_fault || HAL_GetTick()-last_poll_ms>REF_RX_MAX_GAP_MS) {
    rx_fault=true; Referee_HandleOffline(ref); return DEVICE_ERR;
  }
  last_poll_ms=now;
  if (copied) {
    ref->last_rx_ms=now;
    RefStream_Feed(&ref->stream,rxchunk,copied,Referee_OnFrame,ref);
  }
  if (rx_fault) {Referee_HandleOffline(ref); return DEVICE_ERR;}
  now=HAL_GetTick();
  if (!Ref27_LinkFresh(&ref->data,now)) {
    ref->ref_status=REF_STATUS_OFFLINE;
    Ref27_Invalidate(&ref->data);
  } else {
    ref->ref_status=REF_STATUS_RUNNING;
    if(ref->data.meta[REF27_STATUS].seen &&
       !Ref27_Fresh(&ref->data,REF27_STATUS,now,REF27_CORE_TIMEOUT_MS)) {
      /* A stale identity must not keep an earlier event/allowance alive. */
      ref->data.meta[REF27_STATUS].seen=0;
      ref->data.meta[REF27_SHOOT].seen=0;
      ref->data.meta[REF27_ALLOWANCE].seen=0;
      ++ref->data.session_epoch;
    }
    if(!Ref27_Fresh(&ref->data,REF27_POWER,now,REF27_CORE_TIMEOUT_MS)) ref->data.meta[REF27_POWER].seen=0;
  }
  return DEVICE_OK;
}

bool Referee_CheckTXReady(void) {
  UART_HandleTypeDef *uart=BSP_UART_GetHandle(BSP_UART_REF);
  return uart && uart->gState==HAL_UART_STATE_READY;
}
int8_t Referee_StartSend(uint8_t *data,uint32_t len) {
  if (!data || len>REF27_MAX_COMMON_FRAME || len<9u) return DEVICE_ERR;
  if (!Referee_CheckTXReady()) return DEVICE_ERR;
  return HAL_UART_Transmit_DMA(BSP_UART_GetHandle(BSP_UART_REF),data,(uint16_t)len)==HAL_OK
         ?DEVICE_OK:DEVICE_ERR;
}
int8_t Referee_MoveData(void *data,void *tmp,uint32_t len) {
  if (!len || !data || !tmp) return DEVICE_ERR;
  memcpy(tmp,data,len); memset(data,0,len); return DEVICE_OK;
}
int8_t Referee_SetHeader(Referee_Interactive_Header_t *header,
                         Referee_StudentCMDID_t cmd_id,uint8_t sender_id) {
  uint16_t client;
  if (!header || !Ref27_ClientID(sender_id,&client)) return DEVICE_ERR;
  header->data_cmd_id=(uint16_t)cmd_id;
  header->sender_ID=sender_id;
  header->receiver_ID=client;
  return DEVICE_OK;
}

/* Explicit 2027 figure wire encoding (not compiler-specific bitfield memcpy). */
static void Referee_EncodeFigure(uint8_t *p,const UI_Ele_t *g) {
  Ref27_EncodeFigure(p,g->name,g->type_op,g->type_ele,g->layer,g->color,
      g->angle_start,g->angle_end,g->width,g->x_start,g->y_start,
      g->radius,g->x_end,g->y_end);
}
int8_t Referee_PackUI(Referee_UI_t *ui,Referee_t *ref) {
  uint8_t n=0, padded=0, kind=0, i;
  uint16_t sub=0, client, len=0, total;
  uint32_t now=HAL_GetTick();
  uint8_t robot_id=ref->data.robot_status.robot_id;
  if (!Ref27_Fresh(&ref->data,REF27_STATUS,now,REF27_CORE_TIMEOUT_MS) ||
      !Ref27_ClientID(robot_id,&client)) return DEVICE_ERR;
  if (!Referee_CheckTXReady() || (tx_started && now-last_tx_ms<REF_UI_TX_INTERVAL_MS)) return DEVICE_OK;
  if (ui->del_counter>REF_UI_MAX_DEL_NUM || ui->grapic_counter>REF_UI_MAX_GRAPIC_NUM ||
      ui->character_counter>REF_UI_MAX_STRING_NUM) return DEVICE_ERR;
  memset(txbuf,0,sizeof(txbuf));
  if (ui->del_counter) {
    kind=1; sub=REF_STDNT_CMD_ID_UI_DEL; len=2;
    txbuf[13]=ui->del[0].del_operation; txbuf[14]=ui->del[0].layer;
  } else if (ui->grapic_counter) {
    kind=2; n=ui->grapic_counter;
    if (n==1) {padded=1; sub=REF_STDNT_CMD_ID_UI_DRAW1;}
    else if (n==2) {padded=2; sub=REF_STDNT_CMD_ID_UI_DRAW2;}
    else if (n<=5) {padded=5; sub=REF_STDNT_CMD_ID_UI_DRAW5;}
    else {padded=7; sub=REF_STDNT_CMD_ID_UI_DRAW7;}
    len=(uint16_t)(15u*padded);
    for(i=0;i<n;i++) Referee_EncodeFigure(txbuf+13u+15u*i,&ui->grapic[i]);
    /* Zero-padded entries use operation=0 (no operation). */
  } else if (ui->character_counter) {
    uint8_t char_len=0;
    UI_Ele_t graphic=ui->character_data[0].grapic;
    kind=3; sub=REF_STDNT_CMD_ID_UI_STR; len=45;
    while(char_len<30u && ui->character_data[0].character[char_len]) ++char_len;
    graphic.angle_end=char_len;
    Referee_EncodeFigure(txbuf+13,&graphic);
    memcpy(txbuf+28,ui->character_data[0].character,char_len);
  } else return DEVICE_OK;
  total=Ref27_BuildInteraction(txbuf,sub,robot_id,client,len,tx_seq);
  if (!total || Referee_StartSend(txbuf,total)!=DEVICE_OK) {ref->tx_fail++; return DEVICE_ERR;}
  tx_seq++; ref->tx_ok++; tx_started=true; last_tx_ms=now;
  /* Remove queued data only after HAL has accepted the transfer. DMA buffer
     is not modified again until the UART becomes ready. */
  if(kind==1) {
    --ui->del_counter;
    memmove(ui->del,ui->del+1,ui->del_counter*sizeof(ui->del[0]));
    memset(&ui->del[ui->del_counter],0,sizeof(ui->del[0]));
  } else if(kind==2) {ui->grapic_counter=0; memset(ui->grapic,0,sizeof(ui->grapic));}
  else {
    --ui->character_counter;
    memmove(ui->character_data,ui->character_data+1,ui->character_counter*sizeof(ui->character_data[0]));
    memset(&ui->character_data[ui->character_counter],0,sizeof(ui->character_data[0]));
  }
  return DEVICE_OK;
}

UI_Ele_t *Referee_GetGrapicAdd(Referee_UI_t *ref_ui) {
  if (ref_ui->grapic_counter >= REF_UI_MAX_GRAPIC_NUM)
    return NULL;
  else
    { UI_Ele_t *p=&ref_ui->grapic[ref_ui->grapic_counter++]; memset(p,0,sizeof(*p)); return p; }
}

UI_Drawcharacter_t *Referee_GetCharacterAdd(Referee_UI_t *ref_ui) {
  if (ref_ui->character_counter >= REF_UI_MAX_STRING_NUM)
    return NULL;
  else
    { UI_Drawcharacter_t *p=&ref_ui->character_data[ref_ui->character_counter++]; memset(p,0,sizeof(*p)); return p; }
}

UI_Del_t *Referee_GetDelAdd(Referee_UI_t *ref_ui) {
  if (ref_ui->del_counter >= REF_UI_MAX_DEL_NUM)
    return NULL;
  else
    { UI_Del_t *p=&ref_ui->del[ref_ui->del_counter++]; memset(p,0,sizeof(*p)); return p; }
}

uint8_t Referee_PraseCmd(Referee_UI_t *ref_ui, CMD_UI_t cmd) {
  switch (cmd) {
    /* Demo */
    case CMD_UI_NOTHING:
      /* 字符 */
      UI_DrawCharacter(Referee_GetCharacterAdd(ref_ui), "0",
                       UI_GRAPIC_OPERATION_ADD, UI_GRAPIC_LAYER_AUTOAIM,
                       RED_BLUE, UI_DEFAULT_WIDTH, 100, 100, 200, 200, "Demo");
      /* 直线 */
      UI_DrawLine(Referee_GetGrapicAdd(ref_ui), "2", UI_GRAPIC_OPERATION_ADD,
                  UI_GRAPIC_LAYER_AUTOAIM, RED_BLUE, UI_DEFAULT_WIDTH, 960, 540,
                  960, 240);
      /* 圆形 */
      UI_DrawCycle(Referee_GetGrapicAdd(ref_ui), "1", UI_GRAPIC_OPERATION_ADD,
                   UI_GRAPIC_LAYER_AUTOAIM, RED_BLUE, UI_DEFAULT_WIDTH, 900,
                   500, 10);
      /* 删除 */
      UI_DelLayer(Referee_GetDelAdd(ref_ui), UI_DEL_OPERATION_DEL,
                  UI_GRAPIC_LAYER_AUTOAIM);
      break;
    case CMD_UI_AUTO_AIM_START:
      UI_DrawCharacter(Referee_GetCharacterAdd(ref_ui), "1",
                       UI_GRAPIC_OPERATION_ADD, UI_GRAPIC_LAYER_AUTOAIM,
                       RED_BLUE, UI_DEFAULT_WIDTH * 10, 50, UI_DEFAULT_WIDTH,
                       ref_ui->screen->width * 0.8,
                       ref_ui->screen->height * 0.5, "AUTO");
      break;
    case CMD_UI_AUTO_AIM_STOP:
      UI_DelLayer(Referee_GetDelAdd(ref_ui), UI_DEL_OPERATION_DEL,
                  UI_GRAPIC_LAYER_AUTOAIM);

    default:
      return -1;
  }
  return 0;
}

uint8_t Referee_PackCap(Referee_ForCap_t *cap,const Referee_t *ref) {
  uint32_t now=HAL_GetTick();
  memset(cap,0,sizeof(*cap));
  /* Link offline is distinct from an online link with invalid/disabled power data. */
  cap->ref_status=ref->ref_status;
  if (ref->ref_status==REF_STATUS_OFFLINE) {
    cap->chassis_power_limit=CHASSIS_POWER_MAX_WITHOUT_REF;
  } else if (Ref27_CoreFresh(&ref->data,now) && (ref->data.robot_status.power_output&2u)) {
    cap->chassis_power_limit=ref->data.robot_status.chassis_power_limit;
    cap->chassis_pwr_buff=ref->data.power_heat.chassis_pwr_buff;
    cap->status_ms=ref->data.meta[REF27_STATUS].last_ms;
    cap->power_ms=ref->data.meta[REF27_POWER].last_ms;
  }
  return 0;
}
uint8_t Referee_PackAI(Referee_ForAI_t *ai,const Referee_t *ref) {
  uint32_t now=HAL_GetTick();
  memset(ai,0,sizeof(*ai));
  ai->ref_status=ref->ref_status;

  if (ref->ref_status==REF_STATUS_RUNNING) {
    /*
     * 实测弹速在每次发弹后更新，优先级最高；即使不是刚收到，最近一次
     * 裁判系统实测值仍比离线默认值更符合当前摩擦轮状态。
     */
    if (ref->data.meta[REF27_SHOOT].seen &&
        isfinite(ref->data.shoot_data.bullet_speed) &&
        ref->data.shoot_data.bullet_speed >= 5.0f &&
        ref->data.shoot_data.bullet_speed <= 40.0f) {
      ai->bullet_speed=ref->data.shoot_data.bullet_speed;
      ai->bullet_speed_ms=ref->data.meta[REF27_SHOOT].last_ms;
      ai->bullet_speed_valid=true;
    } else if (Ref27_Fresh(&ref->data,REF27_STATUS,now,
                           REF27_CORE_TIMEOUT_MS) &&
               isfinite(ref->data.robot_status.bullet_speed_limit) &&
               ref->data.robot_status.bullet_speed_limit >= 5.0f &&
               ref->data.robot_status.bullet_speed_limit <= 40.0f) {
      /* 尚未发弹时使用裁判系统规则弹速上限，仍然属于裁判系统数据。 */
      ai->bullet_speed=ref->data.robot_status.bullet_speed_limit;
      ai->bullet_speed_ms=ref->data.meta[REF27_STATUS].last_ms;
      ai->bullet_speed_valid=true;
    }
  }
  return 0;
}
uint8_t Referee_PackChassis(Referee_ForChassis_t *chassis,const Referee_t *ref) {
  uint32_t now=HAL_GetTick();
  memset(chassis,0,sizeof(*chassis));
  chassis->ref_status=ref->ref_status;
  if (ref->ref_status==REF_STATUS_OFFLINE) {
    chassis->chassis_power_limit=CHASSIS_POWER_MAX_WITHOUT_REF;
  } else if (Ref27_CoreFresh(&ref->data,now)) {
    chassis->chassis_enabled=(ref->data.robot_status.power_output&2u)!=0;
    chassis->chassis_power_limit=ref->data.robot_status.chassis_power_limit;
    chassis->chassis_pwr_buff=ref->data.power_heat.chassis_pwr_buff;
    chassis->status_ms=ref->data.meta[REF27_STATUS].last_ms;
    chassis->power_ms=ref->data.meta[REF27_POWER].last_ms;
  }
  return 0;
}
uint8_t Referee_PackShoot(Referee_ForShoot_t *shoot,Referee_t *ref) {
  /* Read-only telemetry: validity is per packet, not inferred from link state.
     This is not an actuator authorization; Task_CtrlShoot stays inhibited. */
  uint32_t now=HAL_GetTick();
  memset(shoot,0,sizeof(*shoot));
  shoot->status_valid=Ref27_Fresh(&ref->data,REF27_STATUS,now,REF27_CORE_TIMEOUT_MS);
  shoot->power_valid=Ref27_Fresh(&ref->data,REF27_POWER,now,REF27_CORE_TIMEOUT_MS);
  shoot->allowance_valid=Ref27_Fresh(&ref->data,REF27_ALLOWANCE,now,REF27_CORE_TIMEOUT_MS);
  shoot->shoot_seen=ref->data.meta[REF27_SHOOT].seen!=0;
  if(shoot->status_valid) {
    shoot->robot_status=ref->data.robot_status;
    shoot->status_ms=ref->data.meta[REF27_STATUS].last_ms;
  }
  if(shoot->power_valid) {
    shoot->power_heat=ref->data.power_heat;
    shoot->power_ms=ref->data.meta[REF27_POWER].last_ms;
  }
  if(shoot->shoot_seen) {
    shoot->shoot_data=ref->data.shoot_data;
    shoot->shoot_ms=ref->data.meta[REF27_SHOOT].last_ms;
  }
  if(shoot->allowance_valid) {
    shoot->allowance=ref->data.bullet_remain;
    shoot->allowance_ms=ref->data.meta[REF27_ALLOWANCE].last_ms;
  }
  if(shoot->status_valid && shoot->power_valid) shoot->ref_status=REF_STATUS_RUNNING;
  return 0;
}

/* No new control paths: the dashboard reports existing local modes and raw
 * referee data. The original 0x0301 transport remains capped at 25 Hz. */
static const char *Referee_ChassisLabel(CMD_ChassisMode_t mode) {
  switch(mode) {
    case CHASSIS_MODE_RELAX:return "RELAX";
    case CHASSIS_MODE_BREAK:return "BRAKE";
    case CHASSIS_MODE_FOLLOW_GIMBAL:return "FOLLOW";
    case CHASSIS_MODE_FOLLOW_GIMBAL_35:return "FOLLOW35";
    case CHASSIS_MODE_ROTOR:return "ROTOR";
    case CHASSIS_MODE_INDENPENDENT:return "INDEP";
    case CHASSIS_MODE_OPEN:return "OPEN";
    default:return "--";
  }
}
static const char *Referee_GimbalLabel(CMD_GimbalMode_t mode) {
  switch(mode) {
    case GIMBAL_MODE_RELAX:return "RELAX";
    case GIMBAL_MODE_ABSOLUTE:return "ABS";
    case GIMBAL_MODE_RELATIVE:return "REL";
    default:return "--";
  }
}
static bool Referee_LocalFresh(uint8_t seen,uint32_t last,uint32_t now) {
  return seen && (uint32_t)(now-last)<=REF27_DASH_LOCAL_TIMEOUT_MS;
}
uint8_t Referee_UIRefresh(Referee_UI_t *ui,Referee_t *ref) {
  Ref27_DashAction_t action;
  Ref27_DashLocal_t local;
  Ref27_DashRow_t row;
  uint16_t client,sub,len,total;
  uint32_t now=HAL_GetTick();
  uint8_t id=ref->data.robot_status.robot_id;
  if(!Ref27_Fresh(&ref->data,REF27_STATUS,now,REF27_CORE_TIMEOUT_MS) ||
     !Ref27_ClientID(id,&client)) {
    Ref27_DashReset(&ui->dashboard);
    return 0;
  }
  if(!Referee_CheckTXReady() || (tx_started && (uint32_t)(now-last_tx_ms)<REF_UI_TX_INTERVAL_MS)) return 0;
  if(!Ref27_DashNext(&ui->dashboard,id,ref->data.session_epoch,now,&action)) return 0;
  memset(&local,0,sizeof(local));
  if(Referee_LocalFresh(ui->chassis_seen,ui->chassis_ms,now)) {
    local.chassis=Referee_ChassisLabel(ui->chassis_ui.mode);
    local.angle=ui->chassis_ui.angle;
    local.angle_valid=isfinite(local.angle);
  }
  if(Referee_LocalFresh(ui->gimbal_seen,ui->gimbal_ms,now)) local.gimbal=Referee_GimbalLabel(ui->gimbal_ui.mode);
  if(Referee_LocalFresh(ui->cmd_seen,ui->cmd_ms,now)) local.input=ui->cmd_pc?"PC":"RC";
  if(Referee_LocalFresh(ui->cap_seen,ui->cap_ms,now) && ui->cap_ui.status==CAN_CAP_STATUS_RUNNING) {
    local.cap_percentage=ui->cap_ui.percentage;
    local.cap_valid=isfinite(local.cap_percentage)&&local.cap_percentage>=0.0f&&local.cap_percentage<=1.0f;
  }
  memset(txbuf,0,sizeof(txbuf));
  if(action.kind==1u) {
    sub=REF_STDNT_CMD_ID_UI_DEL; len=2;
    txbuf[13]=UI_DEL_OPERATION_DEL; txbuf[14]=action.index;
  } else if(action.index<REF27_DASH_ROWS) {
    sub=REF_STDNT_CMD_ID_UI_STR; len=45;
    Ref27_DashFormat(&row,action.index,&ref->data,&local,now);
    Ref27_DashEncodeRow(txbuf+13,&row,action.op);
  } else {
    /* Fixed neutral direction marker and capacitor indicator, not a sight. */
    static const uint8_t direction_name[3]={'R','2','X'},cap_name[3]={'R','2','Y'};
    unsigned x=768,y=216,angle=0;
    sub=REF_STDNT_CMD_ID_UI_DRAW2;len=30;
    if(local.angle_valid) {
      x=(unsigned)(768.0f+sinf(local.angle)*46.0f);
      y=(unsigned)(216.0f+cosf(local.angle)*46.0f);
    }
    Ref27_EncodeFigure(txbuf+13,direction_name,action.op,0,REF27_DASH_LAYER,
       local.angle_valid?GREEN:YELLOW,0,0,5,768,216,0,x,y);
    if(local.cap_valid) angle=(unsigned)(local.cap_percentage*360.0f);
    Ref27_EncodeFigure(txbuf+28,cap_name,action.op,4,REF27_DASH_LAYER,
       local.cap_valid?GREEN:YELLOW,0,local.cap_valid?angle:360u,5,1152,216,0,50,50);
  }
  total=Ref27_BuildInteraction(txbuf,sub,id,client,len,tx_seq);
  if(!total || Referee_StartSend(txbuf,total)!=DEVICE_OK) {
    ref->tx_fail++; return 1; /* no commit, rebuild latest data on retry */
  }
  tx_seq++; ref->tx_ok++; tx_started=true; last_tx_ms=now;
  Ref27_DashCommit(&ui->dashboard,now);
  return 0;
}
