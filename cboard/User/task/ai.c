/*
  AI upper-computer communication task.

  This task now speaks the SP serial protocol used by io::Gimbal.  The rest of
  the C-board control pipeline is unchanged: received absolute SP targets are
  converted here to the existing CMD_Host_t incremental interface and posted
  to task_runtime.msgq.cmd.raw.host.
*/

#include "device\ai.h"
#include "device/ai_pose_telemetry.h"
#include "device\referee.h"

#include <string.h>

#include "task\user_task.h"

#define AI_SP_STATE_TX_DIVIDER (2u) /* 500 Hz任务中每2周期发送一次：250 Hz */

#ifdef DEBUG
AI_t ai;
AHRS_Quaternion_t quat;
Referee_ForAI_t referee_ai;
AI_PoseSample_t ai_pose_latest;
Chassis_Motion_t chassis_motion_latest;
uint32_t ai_sp_sent, ai_sp_send_busy, ai_host_cmd_published;
#else
static AI_t ai;
static AHRS_Quaternion_t quat;
static Referee_ForAI_t referee_ai;
static AI_PoseSample_t ai_pose_latest;
static Chassis_Motion_t chassis_motion_latest;
static uint32_t ai_sp_sent, ai_sp_send_busy, ai_host_cmd_published;
#endif

void Task_Ai(void *argument) {
  const uint32_t delay_tick = osKernelGetTickFreq() / TASK_FREQ_AI;
  uint32_t tick;
  CMD_AI_Status_t ai_status = AI_STATUS_STOP;
  CMD_Host_t host_cmd;
  bool have_pose = false;
  bool have_chassis_motion = false;
  uint8_t state_tx_divider = 0u;

  (void)argument;
  AI_Init(&ai);

  /* Remove any command left by a previous firmware session. */
  osMessageQueueReset(task_runtime.msgq.cmd.raw.host);

  tick = osKernelGetTickCount();
  while (1) {
    osStatus_t pose_status = osErrorResource;
    osStatus_t status_status;

#ifdef DEBUG
    task_runtime.stack_water_mark.ai = osThreadGetStackSpace(osThreadGetId());
#endif

    tick += delay_tick;

    /* 1) Receive the newest SP io::VisionToGimbal command. */
    AI_PollUSB(&ai);

    /* 2) Snapshot the newest IMU pose produced by Task_AttiEsti. */
    if (task_runtime.msgq.ai.pose != NULL) {
      pose_status =
          osMessageQueueGet(task_runtime.msgq.ai.pose, &ai_pose_latest, NULL, 0);
    }
    if (pose_status == osOK) {
      quat = ai_pose_latest.quat; /* retain the original Watch variable */
      have_pose = true;
    }
    if (task_runtime.msgq.ai.chassis_motion != NULL &&
        osMessageQueueGet(task_runtime.msgq.ai.chassis_motion,
                          &chassis_motion_latest, NULL, 0) == osOK) {
      have_chassis_motion = true;
    }

    /* 3) Mirror the existing C-board AI selector to SP GimbalMode. */
    status_status =
        osMessageQueueGet(task_runtime.msgq.cmd.ai, &ai_status, NULL, 0);
    (void)status_status;
    AI_SetStatus(&ai, ai_status);

    /* 保存最近一次裁判系统状态，弹速选择在下方统一完成。 */
    (void)osMessageQueueGet(task_runtime.msgq.referee.ai, &referee_ai, NULL, 0);

    /* 4) 63字节状态固定250 Hz；控制接收和云台闭环仍保持500 Hz。 */
    state_tx_divider =
        (uint8_t)((state_tx_divider + 1u) % AI_SP_STATE_TX_DIVIDER);
    if (pose_status == osOK && state_tx_divider == 0u) {
      const uint32_t pose_age =
          (uint32_t)(osKernelGetTickCount() - ai_pose_latest.sample_ms);

      if (pose_age <= AI_POSE_MAX_AGE_MS) {
        float bullet_speed = task_runtime.cfg.robot_param->shoot.bullet_speed;

        if (referee_ai.ref_status == REF_STATUS_RUNNING) {
          /* 裁判系统在线后禁止回退到离线默认值。 */
          if (referee_ai.bullet_speed_valid) {
            bullet_speed = referee_ai.bullet_speed;
          } else {
            /*
             * 显式发送0表示“裁判系统在线但弹速尚不可用”。姿态帧仍连续发送，
             * 避免视觉误判串口掉线；视觉会只暂停控制/开火，不会使用离线18 m/s。
             */
            bullet_speed = 0.0f;
          }
        }

        if (AI_SendSPState(
                &ai, &ai_pose_latest.quat, &ai_pose_latest.eulr,
                &ai_pose_latest.gyro, bullet_speed,
                ai_pose_latest.sample_seq, ai_pose_latest.sample_ms,
                (have_chassis_motion &&
                 (uint32_t)(osKernelGetTickCount() -
                            chassis_motion_latest.sample_ms) <= 20u)
                    ? &chassis_motion_latest
                    : NULL) == DEVICE_OK) {
          ++ai_sp_sent;
        } else {
          ++ai_sp_send_busy;
        }
      }
    }

    /*
     * 5) SP -> C board control.
     * Only publish while the existing C-board mode asks for host/AI control.
     * Task_Command still decides whether host overwrite is actually enabled.
     */
    if (have_pose && ai_status != AI_STATUS_STOP) {
      bool built = AI_BuildHostCommand(&ai, &ai_pose_latest.eulr, &host_cmd);

      /* Link loss / SP mode 0 still publishes a zero, non-fire command. */
      if (!built) {
        memset(&host_cmd, 0, sizeof(host_cmd));
      }

      /* Latest command wins; avoid backlog adding stale deltas later. */
      osMessageQueueReset(task_runtime.msgq.cmd.raw.host);
      if (osMessageQueuePut(task_runtime.msgq.cmd.raw.host, &host_cmd, 0, 0) ==
          osOK)
        ++ai_host_cmd_published;
    } else {
      AI_ResetControlSync(&ai);
      osMessageQueueReset(task_runtime.msgq.cmd.raw.host);
    }

    osDelayUntil(tick);
  }
}
