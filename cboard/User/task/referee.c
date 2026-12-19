/*
  裁判系统任务。

  负责裁判系统的接收和发送。
*/

/* Includes ----------------------------------------------------------------- */
#include "device\referee.h"

#include "bsp\usb.h"
#include "task\user_task.h"

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */
#ifdef DEBUG
Referee_t ref;
Referee_UI_t ui;
CMD_UI_t ref_cmd;
Referee_ForCap_t for_cap;
Referee_ForAI_t for_ai;
Referee_ForChassis_t for_chassis;
Referee_ForShoot_t for_shoot;
#else
static Referee_t ref;
static Referee_UI_t ui;
static CMD_UI_t ref_cmd;
static Referee_ForCap_t for_cap;
static Referee_ForAI_t for_ai;
static Referee_ForChassis_t for_chassis;
static Referee_ForShoot_t for_shoot;
#endif

/* Private function --------------------------------------------------------- */
/* Exported functions ------------------------------------------------------- */

/**
 * \brief 裁判系统
 *
 * \param argument 未使用
 */
void Task_Referee(void *argument) {
  (void)argument;
  osDelay(TASK_INIT_DELAY_REFEREE);
  const uint32_t period = (osKernelGetTickFreq()+TASK_FREQ_REFEREE-1u)/TASK_FREQ_REFEREE;
  uint32_t tick=osKernelGetTickCount();
  bool init_ok=Referee_Init(&ref,&ui,&(task_runtime.cfg.pilot_cfg->param.screen))==DEVICE_OK;
  while(1) {
#ifdef DEBUG
    task_runtime.stack_water_mark.referee=osThreadGetStackSpace(osThreadGetId());
#endif
    if(init_ok && Referee_StartReceiving(&ref)==DEVICE_OK) Referee_Parse(&ref);
    else Referee_HandleOffline(&ref);
    Referee_PackCap(&for_cap,&ref);
    Referee_PackAI(&for_ai,&ref);
    Referee_PackShoot(&for_shoot,&ref);
    Referee_PackChassis(&for_chassis,&ref);
    osMessageQueueReset(task_runtime.msgq.referee.cap);
    osMessageQueuePut(task_runtime.msgq.referee.cap,&for_cap,0,0);
    osMessageQueueReset(task_runtime.msgq.referee.ai);
    osMessageQueuePut(task_runtime.msgq.referee.ai,&for_ai,0,0);
    osMessageQueueReset(task_runtime.msgq.referee.chassis);
    osMessageQueuePut(task_runtime.msgq.referee.chassis,&for_chassis,0,0);
    osMessageQueueReset(task_runtime.msgq.referee.shoot);
    osMessageQueuePut(task_runtime.msgq.referee.shoot,&for_shoot,0,0);

    /* Keep local source validity separate from referee packet validity. */
    uint32_t now=HAL_GetTick();
    if(osMessageQueueGet(task_runtime.msgq.ui.cap,&ui.cap_ui,NULL,0)==osOK) {ui.cap_seen=1;ui.cap_ms=now;}
    if(osMessageQueueGet(task_runtime.msgq.ui.chassis,&ui.chassis_ui,NULL,0)==osOK) {ui.chassis_seen=1;ui.chassis_ms=now;}
    if(osMessageQueueGet(task_runtime.msgq.ui.gimbal,&ui.gimbal_ui,NULL,0)==osOK) {ui.gimbal_seen=1;ui.gimbal_ms=now;}
    osMessageQueueGet(task_runtime.msgq.ui.shoot,&ui.shoot_ui,NULL,0);
    if(osMessageQueueGet(task_runtime.msgq.ui.cmd,&ui.cmd_pc,NULL,0)==osOK) {ui.cmd_seen=1;ui.cmd_ms=now;}
    /* This bench dashboard is status-only. Drain obsolete demo/AI UI events;
       never translate them or map messages into new control actions. */
    {
      unsigned i;
      for(i=0;i<6u && osMessageQueueGet(task_runtime.msgq.cmd.referee,&ref_cmd,NULL,0)==osOK;i++) { }
    }
    if(init_ok) Referee_UIRefresh(&ui,&ref);
    tick+=period;
    if((int32_t)(tick-osKernelGetTickCount())<=0) tick=osKernelGetTickCount()+period;
    osDelayUntil(tick);
  }
}
