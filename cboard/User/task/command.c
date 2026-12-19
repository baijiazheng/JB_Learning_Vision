/*
  命令接收任务。

  接收机器人的控制指令。

  从DR16中接收数据，转换为通用的CMD_RC_t控制信号。
  根据CMD_RC_t计算最终命令CMD_t。
  把计算好的CMD_t细分后放到对应的消息队列中。
  超时未收到则认为是丢控等特殊情况，把CMD_RC_t中的内容置零，
  在后续的CMD_Parse中会根据此内容发现错误，保证机器人不失控。
*/

/* Includes ----------------------------------------------------------------- */
#include <string.h>

#include "device\dr16.h"
#include "task\user_task.h"

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
#define CMD_HOST_FIRE_HOLD_MS (20u)
#define CMD_HOST_FF_HOLD_MS (30u)
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */
#ifdef DEBUG
CMD_RC_t rc;
CMD_Host_t host;
CMD_t cmd;
#else
static CMD_RC_t rc;
static CMD_Host_t host;
static CMD_t cmd;
#endif

/* Private function --------------------------------------------------------- */
/* Exported functions ------------------------------------------------------- */

/**
 * \brief 控制指令接收
 *
 * \param argument 未使用
 */
void Task_Command(void *argument) {
  (void)argument; /* 未使用argument，消除警告 */

  /* 计算任务运行到指定频率需要等待的tick数 */
  const uint32_t delay_tick = osKernelGetTickFreq() / TASK_FREQ_CTRL_COMMAND;

  /* 初始化指令处理 */
  CMD_Init(&cmd, &(task_runtime.cfg.pilot_cfg->param));
  uint32_t tick = osKernelGetTickCount(); /* 控制任务运行频率的计时 */
  bool host_fire_valid = false;
  bool host_fire_last = false;
  uint32_t host_fire_last_tick = 0u;
  bool host_ff_valid = false;
  uint32_t host_ff_last_tick = 0u;
  AHRS_Eulr_t host_ff_last = {0};

  /* 用于计算遥控器数据频率 */
  while (1) {
#ifdef DEBUG
    /* 记录任务所使用的的栈空间 */
    task_runtime.stack_water_mark.command =
        osThreadGetStackSpace(osThreadGetId());
#endif
    tick += delay_tick; /* 计算下一个唤醒时刻 */

    osKernelLock(); /* 锁住RTOS内核防止控制过程中断，造成错误 */

    /* 将接收机数据解析为指令数据 */
    if (osMessageQueueGet(task_runtime.msgq.cmd.raw.rc, &rc, 0, 0) == osOK)
      CMD_ParseRc(&rc, &cmd, 1.0f / (float)TASK_FREQ_CTRL_COMMAND);

    /* 前馈只允许由本周期的新视觉命令写入，退出视觉后立即清零。 */
    cmd.gimbal.omega_ff.yaw = 0.0f;
    cmd.gimbal.omega_ff.pit = 0.0f;
    cmd.gimbal.omega_ff.rol = 0.0f;
	
	
	
	
	/* ===== 临时视觉跟随测试 ===== */
	//cmd.ai_status = AI_STATUS_AUTOAIM;
	//cmd.host_overwrite = true;
	/* ========================== */
	
	
	
	/* ===== 临时视觉跟随测试 ===== */
	//cmd.ai_status = AI_STATUS_AUTOAIM;
	//cmd.host_overwrite = true;
	//cmd.gimbal.mode = GIMBAL_MODE_ABSOLUTE;
   /* ========================== */
    /* 判断是否需要让上位机覆写指令 */
    const uint32_t now = osKernelGetTickCount();
    if (CMD_CheckHostOverwrite(&cmd)) {
      osStatus_t host_status =
          osMessageQueueGet(task_runtime.msgq.cmd.raw.host, &host, 0, 0);

      /*
       * gimbal_delta 是单周期增量。没有新的视觉命令时不能沿用旧增量，
       * 否则会造成云台继续重复累加上一帧的动作。
       */
      cmd.gimbal.delta_eulr.yaw = 0.0f;
      cmd.gimbal.delta_eulr.pit = 0.0f;

      /* 自瞄期间保持摩擦轮处于准备状态。 */
      cmd.shoot.mode = SHOOT_MODE_LOADED;
      cmd.shoot.fire_mode = CMD_HOST_FIRE_MODE;

      if (host_status == osOK) {
        /* 新的视觉命令拥有本周期的云台和射击控制权。 */
        CMD_ParseHost(
            &host,
            &cmd,
            1.0f / (float)TASK_FREQ_CTRL_COMMAND);

        host_fire_valid = true;
        host_fire_last = host.fire;
        host_fire_last_tick = now;
        host_ff_valid = true;
        host_ff_last = host.gimbal_omega_ff;
        host_ff_last_tick = now;
      } else if (
          host_fire_valid &&
          ((uint32_t)(now - host_fire_last_tick) <=
           CMD_HOST_FIRE_HOLD_MS)) {
        /* 视觉短暂丢帧时，避免 RC 逻辑的 false 造成开火断续。 */
        cmd.shoot.fire = host_fire_last;
      } else {
        /* 超过保持时间仍无视觉命令，进入安全停止开火状态。 */
        host_fire_valid = false;
        cmd.shoot.fire = false;
      }

      /*
       * AI与Command同为500 Hz但并不同相。短暂没有新队列元素时保持上次速度
       * 前馈，避免0/非0交替；角度增量仍保持为0，绝不会重复累加旧目标。
       */
      if (host_status != osOK && host_ff_valid &&
          (uint32_t)(now - host_ff_last_tick) <= CMD_HOST_FF_HOLD_MS) {
        cmd.gimbal.omega_ff = host_ff_last;
      } else if (host_status != osOK &&
                 (!host_ff_valid ||
                  (uint32_t)(now - host_ff_last_tick) > CMD_HOST_FF_HOLD_MS)) {
        host_ff_valid = false;
      }
    } else {
      /* 退出自瞄后，下一次进入必须等待新的视觉命令。 */
      host_fire_valid = false;
      host_ff_valid = false;
    }

    osKernelUnlock(); /* 锁住RTOS内核防止控制过程中断，造成错误 */

    /* 将需要与其他任务分享的数据放到消息队列中 */
    osMessageQueueReset(task_runtime.msgq.cmd.ai);
    osMessageQueuePut(task_runtime.msgq.cmd.ai, &(cmd.ai_status), 0, 0);

    osMessageQueueReset(task_runtime.msgq.cmd.chassis);
    osMessageQueuePut(task_runtime.msgq.cmd.chassis, &(cmd.chassis), 0, 0);

    osMessageQueueReset(task_runtime.msgq.cmd.gimbal);
    osMessageQueuePut(task_runtime.msgq.cmd.gimbal, &(cmd.gimbal), 0, 0);

    osMessageQueueReset(task_runtime.msgq.cmd.shoot);
    osMessageQueuePut(task_runtime.msgq.cmd.shoot, &(cmd.shoot), 0, 0);

    osMessageQueueReset(task_runtime.msgq.ui.cmd);
    osMessageQueuePut(task_runtime.msgq.ui.cmd, &cmd.pc_ctrl, 0, 0);

    /* 存在裁判系统发送命令时，将相应的画图命令放入消息队列中 */
    while (cmd.referee.counter > 0) {
      osMessageQueuePut(task_runtime.msgq.cmd.referee,
                        &(cmd.referee.cmd[--cmd.referee.counter]), 0, 0);
      cmd.referee.cmd[cmd.referee.counter] = CMD_UI_NOTHING;
    }
    osDelayUntil(tick); /* 运行结束，等待下一次唤醒 */
  }
}
