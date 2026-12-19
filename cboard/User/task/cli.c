	/*
  命令行交互界面（Command Line Interface）任务

  实现命令行。

  通过 C 型板 UART1 (USART6) 收发 ASCII 命令。
*/

/* Includes ----------------------------------------------------------------- */
#include <stdbool.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bsp\can.h"
#include "bsp/console.h"
#include "bsp/console_line.h"
#include "bsp/usb.h"
#include "device/ai.h"
#include "component\FreeRTOS_CLI.h"
#include "component\user_math.h"
#include "task.h"
#include "task\user_task.h"

/* Private typedef ---------------------------------------------------------- */
typedef struct {
  uint8_t stage;
} FiniteStateMachine_t;

static bool CLI_ParamEquals(const char *p, BaseType_t plen, const char *literal);

/* Private define ----------------------------------------------------------- */
/* Input length and framing are defined by console_line.h. */

/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */

static const char *const CLI_WELCOME_MESSAGE =
    "\r\n"
//    "  ______         __           _______               __              \r\n"
//    " |   __ \\.-----.|  |--.-----.|   |   |.---.-.-----.|  |_.-----.----.\r\n"
//    " |      <|  _  ||  _  |  _  ||       ||  _  |__ --||   _|  -__|   _|\r\n"
//    " |___|__||_____||_____|_____||__|_|__||___._|_____||____|_____|__|  \r\n"
    " -------------------------------------------------------------------\r\n"
    " FreeRTOS CLI. Type 'help' to view a list of registered commands.   \r\n"
    "\r\n";

/* Command示例 */
static BaseType_t Command_Endian(char *out_buffer, size_t len,
                                 const char *command_string) {
  if (out_buffer == NULL) return pdFALSE;
  (void)command_string; /* 没用到command_string，消除警告 */
  len -= 1;             /* 字符串后面有\0 */

  /* 任务本身相关的内容 */
  uint8_t list[2] = {0x11, 0x22};
  uint16_t force_convert = ((uint16_t *)list)[0];
  uint16_t assembled = (uint16_t)(list[0] | (list[1] << 8));

  static FiniteStateMachine_t fsm; /* 有限状态机 */
  switch (fsm.stage) {
    case 0:
      /* 每个状态内只允许有一个snprintf相关函数，以保证安全 */
      /* 每个snprintf相关函数必须带有长度限制 */
      snprintf(out_buffer, len, "a[2] = {0x11, 0x22}\r\n");
      fsm.stage++;   /* 改变状态机运行状态 */
      return pdPASS; /* 需要继续运行下一状态时返回pdPASS */
    case 1:
      snprintf(out_buffer, len,
               "Force convert to uint16 list, we got: 0x%x\r\n", force_convert);
      fsm.stage++;
      return pdPASS;
    case 2:
      snprintf(out_buffer, len,
               "Manually assemble a[1], a[0], we got: 0x%x\r\n", assembled);
      fsm.stage++;
      return pdPASS;
    case 3:
      if (force_convert == assembled)
        snprintf(out_buffer, len, "Small endian\r\n");
      else
        snprintf(out_buffer, len, "Big endian\r\n");
      fsm.stage++;
      return pdPASS;
    default: /* 结束时状态 */
      snprintf(out_buffer, len, "\r\n");
      fsm.stage = 0;  /* 重置有限状态机 */
      return pdFALSE; /* 不需要继续运行下一状态时返回pdFALSE */
  }
}

static BaseType_t Command_Stats(char *out_buffer, size_t len,
                                const char *command_string) {
  static const char *const task_list_header =
      "\r\n"
      "-------------------Task list--------------------\r\n"
      "Task          State  Priority  Stack\t#\r\n"
      "------------------------------------------------\r\n";

  static const char *const run_time_header =
      "\r\n"
      "-----------------Run time stats-----------------\r\n"
      "Task            Abs Time        Time\r\n"
      "------------------------------------------------\r\n";

  static const char *const heap_header =
      "\r\n"
      "-------------------Heap stats-------------------\r\n"
      "total(B)\tfree(B)\tused(B)\r\n"
      "------------------------------------------------\r\n";

  static const char *const hardware_header =
      "\r\n"
      "-----------------Hardware stats-----------------\r\n"
      "CPU temp(C)\tBettary(V)\r\n"
      "------------------------------------------------\r\n";

  static const char *const config_header =
      "\r\n"
      "------------------Config stats------------------\r\n"
      "Robot param\tPilot config\r\n"
      "------------------------------------------------\r\n";

  if (out_buffer == NULL) return pdFALSE;
  (void)command_string;
  len -= 1;

  /* 堆区信息的相关内容 */
  HeapStats_t heap_stats;

  static FiniteStateMachine_t fsm;
  switch (fsm.stage) {
    case 0:
      strncpy(out_buffer, task_list_header, len);
      fsm.stage++;
      return pdPASS;
    case 1:
      /* 获取任务的列表 */
      vTaskList(out_buffer);
      fsm.stage++;
      return pdPASS;
    case 2:
      strncpy(out_buffer, run_time_header, len);
      fsm.stage++;
      return pdPASS;
    case 3:
      /* 获得任务的运行时间 */
      vTaskGetRunTimeStats(out_buffer);
      fsm.stage++;
      return pdPASS;
    case 4:
      strncpy(out_buffer, heap_header, len);
      fsm.stage++;
      return pdPASS;
    case 5:
      /* 获得堆区的可用空间 */
      vPortGetHeapStats(&heap_stats);
      snprintf(out_buffer, len, "%lu\t\t%lu\t%lu\r\n", (unsigned long)configTOTAL_HEAP_SIZE,
               (unsigned long)heap_stats.xAvailableHeapSpaceInBytes,
               (unsigned long)(configTOTAL_HEAP_SIZE - heap_stats.xAvailableHeapSpaceInBytes));
      fsm.stage++;
      return pdPASS;
    case 6:
      strncpy(out_buffer, hardware_header, len);
      fsm.stage++;
      return pdPASS;
    case 7:
      /* 获取当前CPU温度和电量 */
      snprintf(out_buffer, len, "%f\t%f\r\n", task_runtime.status.cpu_temp,
               task_runtime.status.battery);
      fsm.stage++;
      return pdPASS;
    case 8:
      strncpy(out_buffer, config_header, len);
      fsm.stage++;
      return pdPASS;
    case 9:
      /* 获取机器人和操作手名称 */
      snprintf(out_buffer, len, "%s\t\t%s\r\n",
               task_runtime.cfg.robot_param_name,
               task_runtime.cfg.pilot_cfg_name);
      fsm.stage++;
      return pdPASS;
    default:
      snprintf(out_buffer, len, "\r\n");
      fsm.stage = 0;
      return pdFALSE;
  }
}

static BaseType_t Command_Config(char *out_buffer, size_t len,
                                 const char *command_string) {
  /* 帮助信息，const保证不占用内存空间 */
  static const char *const help_string =
      "\r\n"
      "usage: config <command> [<args>]\r\n"
      "These are commands:\r\n"
      "  help                     Display this message\r\n"
      "  init                     RESET config/calibration after flashing (requires recalibration)\r\n"
      "  list <pilot/robot>       List available config\r\n"
      "  set <pilot/robot> <name> Set config\r\n"
      "\r\n";

  /* case标签必须是编译期整数常量；使用enum兼容标准C/Keil/GCC。 */
  enum { stage_begin = 0, stage_success = 1, stage_end = 2 };

  if (out_buffer == NULL) return pdFALSE;
  len -= 1;

  /* 获取每一段参数的开始地址和长度 */
  BaseType_t command_len, pr_len, name_len;
  const char *command =
      FreeRTOS_CLIGetParameter(command_string, 1, &command_len);
  const char *pr = FreeRTOS_CLIGetParameter(command_string, 2, &pr_len);
  const char *name = FreeRTOS_CLIGetParameter(command_string, 3, &name_len);

  Config_t cfg;

  static FiniteStateMachine_t fsm;
  /* 直接输入config时显示帮助，避免对NULL参数做strncmp导致HardFault。 */
  if (command == NULL) {
    snprintf(out_buffer, len, "%s", help_string);
    fsm.stage = stage_begin;
    return pdFALSE;
  }

  if (CLI_ParamEquals(command, command_len, "help")) {
    /* config help */
    snprintf(out_buffer, len, "%s", help_string);
    fsm.stage = stage_begin;
    return pdFALSE;

  } else if (CLI_ParamEquals(command, command_len, "init")) {
    if ((pr != NULL) || (name != NULL)) goto command_error;

    /* config init */
    switch (fsm.stage) {
      case stage_begin:
        snprintf(out_buffer, len,
                 "\r\nWARNING: config init resets robot/pilot selection AND all stored calibration values.\r\n"
                 "After restart, run cali-gyro and gimbal-calib again.\r\n"
                 "Set Robot config to default and qs.");
        fsm.stage = stage_success;
        return pdPASS;

      case stage_success:
        /* 初始化获取的操作手配置、机器人参数 */
        memset(&cfg, 0, sizeof(cfg));
        cfg.pilot_cfg = Config_GetPilotCfg("qs");
        cfg.robot_param = Config_GetRobotParam("default");
        snprintf(cfg.robot_param_name, 20, "default");
        snprintf(cfg.pilot_cfg_name, 20, "qs");
        Config_Set(&cfg);
        snprintf(out_buffer, len, "\r\nDone.");
        fsm.stage = stage_end;
        return pdPASS;
    }
  } else if (CLI_ParamEquals(command, command_len, "list")) {
    if ((pr == NULL) || (name != NULL)) goto command_error;

    /* config list */
    static uint8_t i = 0;

    if (CLI_ParamEquals(pr, pr_len, "pilot")) {
      /* config list pilot */
      const Config_PilotCfgMap_t *pilot = Config_GetPilotNameMap();
      switch (fsm.stage) {
        case stage_begin:
          snprintf(out_buffer, len, "\r\nAvailable pilot cfg:");
          fsm.stage = stage_success;
          return pdPASS;
        case stage_success:
          if (pilot[i].name != NULL) {
            snprintf(out_buffer, len, "\r\n  %s", pilot[i].name);
            i++;
            fsm.stage = stage_success;
          } else {
            i = 0;
            fsm.stage = stage_end;
          }
          return pdPASS;
      }
    } else if (CLI_ParamEquals(pr, pr_len, "robot")) {
      /* config list robot */
      const Config_RobotParamMap_t *robot = Config_GetRobotNameMap();
      switch (fsm.stage) {
        case stage_begin:
          snprintf(out_buffer, len, "\r\nAvailable robot params:");
          fsm.stage = stage_success;
          return pdPASS;
        case stage_success:
          if (robot[i].name != NULL) {
            snprintf(out_buffer, len, "\r\n  %s", robot[i].name);
            i++;
            fsm.stage = stage_success;
          } else {
            i = 0;
            fsm.stage = stage_end;
          }
          return pdPASS;
      }
    } else {
      goto command_error;
    }

  } else if (CLI_ParamEquals(command, command_len, "set")) {
    if ((pr == NULL) || (name == NULL)) goto command_error;

    /* config set */
    if (CLI_ParamEquals(pr, pr_len, "robot")) {
      /* config set robot */
      if (fsm.stage == stage_begin) {
        Config_Get(&cfg);
        if (Config_GetRobotParam(name) == NULL) {
          snprintf(out_buffer, len, "\r\nFailed: Unknow model.");
          fsm.stage = stage_end;
          return pdPASS;

        } else {
          snprintf(out_buffer, len, "\r\nSucceed.");
          snprintf(cfg.robot_param_name, 20, "%s", name);
          Config_Set(&cfg);
          fsm.stage = stage_success;
          return pdPASS;
        }
      }
    } else if (CLI_ParamEquals(pr, pr_len, "pilot")) {
      /* config set pilot */
      if (fsm.stage == stage_begin) {
        Config_Get(&cfg);
        if (Config_GetPilotCfg(name) == NULL) {
          snprintf(out_buffer, len, "\r\nFailed: Unknow pilot.");
          fsm.stage = stage_end;
          return pdPASS;
        } else {
          snprintf(out_buffer, len, "\r\nSucceed.");
          snprintf(cfg.pilot_cfg_name, 20, "%s", name);
          Config_Set(&cfg);
          fsm.stage = stage_success;
          return pdPASS;
        }
      }
    } else {
      goto command_error;
    }
    if (fsm.stage == stage_success) {
      snprintf(out_buffer, len,
               "\r\nRestart needed for setting to take effect.");
      fsm.stage = stage_end;
      return pdPASS;
    }
  } /* config set */

  if (fsm.stage == stage_end) {
    snprintf(out_buffer, len, "\r\n\r\n");
    fsm.stage = stage_begin;
    return pdFALSE;
  }

command_error:
  snprintf(out_buffer, len,
           "\r\nconfig: invalid command. See 'config help'.\r\n");
  fsm.stage = stage_begin;
  return pdFALSE;
}

static BaseType_t Command_CaliGyro(char *out_buffer, size_t len,
                                   const char *command_string) {
  if (out_buffer == NULL) return pdFALSE;
  (void)command_string;
  len -= 1;

  Config_t cfg;
  AHRS_Gyro_t gyro;
  uint16_t count = 0;
  static float sum_x = 0.0f;
  static float sum_y = 0.0f;
  static float sum_z = 0.0f;
  static float old_x = 0.0f;
  static float old_y = 0.0f;
  static float old_z = 0.0f;
  static float new_x = 0.0f;
  static float new_y = 0.0f;
  static float new_z = 0.0f;
  static uint8_t retry = 0;

  static FiniteStateMachine_t fsm;
  switch (fsm.stage) {
    case 0:
      sum_x = 0.0f;
      sum_y = 0.0f;
      sum_z = 0.0f;
      new_x = 0.0f;
      new_y = 0.0f;
      new_z = 0.0f;
      retry = 0;
      old_x = task_runtime.cfg.cali.bmi088.gyro_offset.x;
      old_y = task_runtime.cfg.cali.bmi088.gyro_offset.y;
      old_z = task_runtime.cfg.cali.bmi088.gyro_offset.z;
      snprintf(out_buffer, len, "\r\nStart gyroscope calibration.\r\n");
      fsm.stage++;
      return pdPASS;

    case 1:
      snprintf(out_buffer, len, "Please make the MCU stable.\r\n");
      fsm.stage++;
      return pdPASS;

    case 2:
      osThreadSuspend(task_runtime.thread.ctrl_gimbal);
      if (osMessageQueueGet(task_runtime.msgq.gimbal.gyro, &gyro, NULL, 5) !=
          osOK) {
        snprintf(out_buffer, len, "Can not get gyro data.\r\n");
        fsm.stage = 7;
        osThreadResume(task_runtime.thread.ctrl_gimbal);
        return pdPASS;
      }
      osThreadResume(task_runtime.thread.ctrl_gimbal);

      if (BMI088_GyroStable(&gyro)) {
        snprintf(out_buffer, len,
                 "Controller is stable. Start calibration.\r\n");
        fsm.stage++;
      } else {
        retry++;
        if (retry < 3) {
          snprintf(out_buffer, len, "Controller is unstable.\r\n");
          fsm.stage = 1;
        } else {
          fsm.stage = 7;
        }
      }
      return pdPASS;

    case 3:
      snprintf(out_buffer, len, "Calibration in progress.\r\n");

      /* BMI088_ParseGyro() already subtracts the active offset. The measured
       * average is therefore residual bias and must be added to the old
       * offset, not used as a replacement absolute offset. */
      while (count < 1000) {
        if (osMessageQueueGet(task_runtime.msgq.gimbal.gyro, &gyro, NULL, 5) ==
            osOK) {
          if (BMI088_GyroStable(&gyro)) {
            sum_x += gyro.x;
            sum_y += gyro.y;
            sum_z += gyro.z;
            count++;
          }
        }
      }

      new_x = old_x + sum_x / (float)count;
      new_y = old_y + sum_y / (float)count;
      new_z = old_z + sum_z / (float)count;
      fsm.stage++;
      return pdPASS;

    case 4:
      snprintf(out_buffer, len,
               "Calibration finished. Write result to flash.\r\n");

      task_runtime.cfg.cali.bmi088.gyro_offset.x = new_x;
      task_runtime.cfg.cali.bmi088.gyro_offset.y = new_y;
      task_runtime.cfg.cali.bmi088.gyro_offset.z = new_z;

      Config_Get(&cfg);
      cfg.cali.bmi088.gyro_offset = task_runtime.cfg.cali.bmi088.gyro_offset;
      Config_Set(&cfg);
      fsm.stage++;
      return pdPASS;

    case 5:
      snprintf(out_buffer, len, "x:%.6f; y:%.6f; z:%.6f;\r\n", new_x,
               new_y, new_z);
      fsm.stage++;
      return pdPASS;

    case 6:
      snprintf(out_buffer, len, "Calibration done.\r\n");
      fsm.stage = 8;
      return pdPASS;

    case 7:
      snprintf(out_buffer, len, "Calibration failed.\r\n");
      fsm.stage = 8;
      return pdPASS;

    default:
      snprintf(out_buffer, len, "\r\n");
      fsm.stage = 0;
      return pdFALSE;
  }
}


#define CLI_GIMBAL_FB_MAX_AGE_MS (20u)
#define CLI_GIMBAL_STABLE_RPM (30.0f)

static bool CLI_ParamEquals(const char *p, BaseType_t plen, const char *literal) {
  if ((p == NULL) || (literal == NULL) || (plen < 0)) return false;
  const size_t n = strlen(literal);
  return ((size_t)plen == n) && (memcmp(p, literal, n) == 0);
}

static bool CLI_AngleValid(float v) {
  return isfinite(v) && (v >= 0.0f) && (v <= M_2PI);
}

static float CLI_EffectiveEncoder(float raw, bool reverse) {
  float out = raw;
  if (reverse) {
    out = M_2PI - out;
    CircleAdd(&out, 0.0f, M_2PI);
  }
  return out;
}

/*
 * CLI与ctrl_gimbal共享同一个gimbal CAN反馈队列，因此读取校准快照时短暂停
 * ctrl_gimbal，避免两个消费者抢同一条消息。快照还必须通过last_update_ms检查，
 * 防止把“队列里刚发布、但电机实际早已离线”的旧CAN数据写进Flash。
 */
static bool CLI_GetFreshGimbalSnapshot(CAN_t *can, char *err, size_t err_len) {
  if (can == NULL) return false;

  const bool can_suspend = (task_runtime.thread.ctrl_gimbal != NULL);
  if (can_suspend) osThreadSuspend(task_runtime.thread.ctrl_gimbal);
  const osStatus_t st = osMessageQueueGet(task_runtime.msgq.can.feedback.gimbal,
                                          can, NULL, 20u);
  if (can_suspend) osThreadResume(task_runtime.thread.ctrl_gimbal);

  if (st != osOK) {
    if (err != NULL) snprintf(err, err_len, "no gimbal CAN snapshot");
    return false;
  }

  const uint32_t now = HAL_GetTick();
  const CAN_MotorFeedback_t *yaw = &can->motor.gimbal.named.yaw;
  const CAN_MotorFeedback_t *pit = &can->motor.gimbal.named.pit;
  const uint32_t yaw_age = now - yaw->last_update_ms;
  const uint32_t pit_age = now - pit->last_update_ms;

  if ((yaw->last_update_ms == 0u) || (pit->last_update_ms == 0u) ||
      (yaw_age > CLI_GIMBAL_FB_MAX_AGE_MS) ||
      (pit_age > CLI_GIMBAL_FB_MAX_AGE_MS)) {
    if (err != NULL)
      snprintf(err, err_len, "stale gimbal CAN (yaw=%lums pit=%lums)",
               (unsigned long)yaw_age, (unsigned long)pit_age);
    return false;
  }

  if (!CLI_AngleValid(yaw->rotor_angle) || !CLI_AngleValid(pit->rotor_angle) ||
      !isfinite(yaw->rotor_speed) || !isfinite(pit->rotor_speed)) {
    if (err != NULL) snprintf(err, err_len, "invalid gimbal CAN values");
    return false;
  }
  return true;
}

static bool CLI_SaveYawZero(char *out_buffer, size_t len) {
  CAN_t can;
  Config_t cfg;
  Config_t verify;
  char err[96] = {0};

  if (!CLI_GetFreshGimbalSnapshot(&can, err, sizeof(err))) {
    snprintf(out_buffer, len, "FAILED: %s.\r\n", err);
    return false;
  }
  if (fabsf(can.motor.gimbal.named.yaw.rotor_speed) > CLI_GIMBAL_STABLE_RPM) {
    snprintf(out_buffer, len,
             "FAILED: yaw is moving (%.1f rpm). Stop the gimbal first.\r\n",
             can.motor.gimbal.named.yaw.rotor_speed);
    return false;
  }

  Config_Get(&cfg);
  cfg.mech_zero.yaw = can.motor.gimbal.named.yaw.rotor_angle;
  Config_Set(&cfg);
  Config_Get(&verify);

  if (fabsf(CircleError(verify.mech_zero.yaw, cfg.mech_zero.yaw, M_2PI)) >
      1.0e-6f) {
    snprintf(out_buffer, len, "FAILED: Flash read-back mismatch.\r\n");
    return false;
  }

  snprintf(out_buffer, len,
           "OK: chassis-follow yaw zero saved.\r\n"
           " raw encoder = %.6f rad (%.2f deg)\r\n"
           " NOTE: this is NOT the Pitch limit or Pitch zero.\r\n"
           " Restart the C-board to apply it.\r\n",
           cfg.mech_zero.yaw, cfg.mech_zero.yaw * M_RAD2DEG_MULT);
  return true;
}

static bool CLI_SavePitchMax(char *out_buffer, size_t len) {
  CAN_t can;
  Config_t cfg;
  Config_t verify;
  char err[96] = {0};

  if (!CLI_GetFreshGimbalSnapshot(&can, err, sizeof(err))) {
    snprintf(out_buffer, len, "FAILED: %s.\r\n", err);
    return false;
  }
  if (fabsf(can.motor.gimbal.named.pit.rotor_speed) > CLI_GIMBAL_STABLE_RPM) {
    snprintf(out_buffer, len,
             "FAILED: pitch is moving (%.1f rpm). Stop the gimbal first.\r\n",
             can.motor.gimbal.named.pit.rotor_speed);
    return false;
  }

  Config_Get(&cfg);
  cfg.gimbal_limit = can.motor.gimbal.named.pit.rotor_angle;
  Config_Set(&cfg);
  Config_Get(&verify);
  if (fabsf(CircleError(verify.gimbal_limit, cfg.gimbal_limit, M_2PI)) >
      1.0e-6f) {
    snprintf(out_buffer, len, "FAILED: Flash read-back mismatch.\r\n");
    return false;
  }

  const float max_eff = CLI_EffectiveEncoder(
      cfg.gimbal_limit, cfg.robot_param->gimbal.reverse.pit);
  float min_eff = max_eff;
  CircleAdd(&min_eff, -cfg.robot_param->gimbal.pitch_travel_rad, M_2PI);

  snprintf(out_buffer, len,
           "OK: Pitch upper limit saved.\r\n"
           " raw max = %.6f rad (%.2f deg)\r\n"
           " effective max/min = %.6f / %.6f rad\r\n"
           " configured travel = %.6f rad (%.2f deg)\r\n"
           " Restart the C-board to apply it.\r\n",
           cfg.gimbal_limit, cfg.gimbal_limit * M_RAD2DEG_MULT, max_eff,
           min_eff, cfg.robot_param->gimbal.pitch_travel_rad,
           cfg.robot_param->gimbal.pitch_travel_rad * M_RAD2DEG_MULT);
  return true;
}

static BaseType_t Command_GimbalCalib(char *out_buffer, size_t len,
                                      const char *command_string) {
  if (out_buffer == NULL) return pdFALSE;
  BaseType_t plen = 0, p2len = 0;
  const char *p = FreeRTOS_CLIGetParameter(command_string, 1, &plen);
  const char *p2 = FreeRTOS_CLIGetParameter(command_string, 2, &p2len);
  if (p2 != NULL) {
    snprintf(out_buffer, len,
             "Too many arguments. Use: gimbal-calib help\r\n");
    return pdFALSE;
  }

  if ((p == NULL) || CLI_ParamEquals(p, plen, "help")) {
    snprintf(out_buffer, len,
             "gimbal-calib commands:\r\n"
             "  gimbal-calib status\r\n"
             "    Show saved/raw/effective calibration values and CAN age.\r\n"
             "  gimbal-calib set-yaw-zero\r\n"
             "    Point turret straight forward, keep still, save chassis-follow Yaw zero.\r\n"
             "  gimbal-calib set-pitch-max\r\n"
             "    Move Pitch to the highest SAFE position, keep still, save upper limit.\r\n"
             "  gimbal-calib measure-pitch-travel\r\n"
             "    After set-pitch-max, move to the lowest SAFE position; prints travel only.\r\n"
             "Safety: leave 1-2 deg from hard stops. Saved values require restart.\r\n");
    return pdFALSE;
  }

  if (CLI_ParamEquals(p, plen, "set-yaw-zero")) {
    (void)CLI_SaveYawZero(out_buffer, len);
    return pdFALSE;
  }
  if (CLI_ParamEquals(p, plen, "set-pitch-max")) {
    (void)CLI_SavePitchMax(out_buffer, len);
    return pdFALSE;
  }

  if (CLI_ParamEquals(p, plen, "status") ||
      CLI_ParamEquals(p, plen, "measure-pitch-travel")) {
    Config_t cfg;
    CAN_t can;
    char err[96] = {0};
    Config_Get(&cfg);
    const bool live = CLI_GetFreshGimbalSnapshot(&can, err, sizeof(err));

    const float yaw_zero_eff = CLI_EffectiveEncoder(
        cfg.mech_zero.yaw, cfg.robot_param->chassis.reverse.yaw);
    const float pitch_max_eff = CLI_EffectiveEncoder(
        cfg.gimbal_limit, cfg.robot_param->gimbal.reverse.pit);
    float pitch_min_eff = pitch_max_eff;
    CircleAdd(&pitch_min_eff, -cfg.robot_param->gimbal.pitch_travel_rad,
              M_2PI);

    if (CLI_ParamEquals(p, plen, "measure-pitch-travel")) {
      if (!live) {
        snprintf(out_buffer, len, "FAILED: %s.\r\n", err);
        return pdFALSE;
      }
      if (fabsf(can.motor.gimbal.named.pit.rotor_speed) >
          CLI_GIMBAL_STABLE_RPM) {
        snprintf(out_buffer, len,
                 "FAILED: pitch is moving (%.1f rpm). Stop it first.\r\n",
                 can.motor.gimbal.named.pit.rotor_speed);
        return pdFALSE;
      }
      const float current_eff = CLI_EffectiveEncoder(
          can.motor.gimbal.named.pit.rotor_angle,
          cfg.robot_param->gimbal.reverse.pit);
      const float measured = CircleError(pitch_max_eff, current_eff, M_2PI);
      snprintf(out_buffer, len,
               "Measured Pitch travel from saved MAX to current position:\r\n"
               "  %.6f rad = %.2f deg\r\n"
               "Current config pitch_travel_rad = %.6f rad = %.2f deg\r\n"
               "This command does NOT write Flash. Use the measured value in config.c after checking mechanics.\r\n",
               measured, measured * M_RAD2DEG_MULT,
               cfg.robot_param->gimbal.pitch_travel_rad,
               cfg.robot_param->gimbal.pitch_travel_rad * M_RAD2DEG_MULT);
      return pdFALSE;
    }

    if (live) {
      const uint32_t now = HAL_GetTick();
      const float pitch_now_eff = CLI_EffectiveEncoder(
          can.motor.gimbal.named.pit.rotor_angle,
          cfg.robot_param->gimbal.reverse.pit);
      snprintf(out_buffer, len,
               "Gimbal calibration status:\r\n"
               " robot=%s  pitch_reverse=%u yaw_reverse=%u\r\n"
               " saved yaw-zero raw/eff = %.6f / %.6f rad\r\n"
               " saved pitch-max raw/eff = %.6f / %.6f rad\r\n"
               " pitch travel = %.6f rad (%.2f deg), derived min=%.6f rad\r\n"
               " live yaw raw=%.6f rpm=%.1f age=%lums\r\n"
               " live pit raw/eff=%.6f / %.6f rpm=%.1f age=%lums\r\n",
               cfg.robot_param_name,
               (unsigned)cfg.robot_param->gimbal.reverse.pit,
               (unsigned)cfg.robot_param->chassis.reverse.yaw,
               cfg.mech_zero.yaw, yaw_zero_eff, cfg.gimbal_limit,
               pitch_max_eff, cfg.robot_param->gimbal.pitch_travel_rad,
               cfg.robot_param->gimbal.pitch_travel_rad * M_RAD2DEG_MULT,
               pitch_min_eff, can.motor.gimbal.named.yaw.rotor_angle,
               can.motor.gimbal.named.yaw.rotor_speed,
               (unsigned long)(now - can.motor.gimbal.named.yaw.last_update_ms),
               can.motor.gimbal.named.pit.rotor_angle, pitch_now_eff,
               can.motor.gimbal.named.pit.rotor_speed,
               (unsigned long)(now - can.motor.gimbal.named.pit.last_update_ms));
    } else {
      snprintf(out_buffer, len,
               "Gimbal calibration status (NO FRESH CAN): %s\r\n"
               " saved yaw-zero raw/eff = %.6f / %.6f rad\r\n"
               " saved pitch-max raw/eff = %.6f / %.6f rad\r\n"
               " pitch travel = %.6f rad (%.2f deg), derived min=%.6f rad\r\n",
               err, cfg.mech_zero.yaw, yaw_zero_eff, cfg.gimbal_limit,
               pitch_max_eff, cfg.robot_param->gimbal.pitch_travel_rad,
               cfg.robot_param->gimbal.pitch_travel_rad * M_RAD2DEG_MULT,
               pitch_min_eff);
    }
    return pdFALSE;
  }

  snprintf(out_buffer, len,
           "Unknown gimbal-calib option. Use: gimbal-calib help\r\n");
  return pdFALSE;
}

static BaseType_t Command_SetMechZero(char *out_buffer, size_t len,
                                      const char *command_string) {
  (void)command_string;
  if (out_buffer == NULL) return pdFALSE;
  if (CLI_SaveYawZero(out_buffer, len)) {
    const size_t used = strlen(out_buffer);
    if (used < len)
      snprintf(out_buffer + used, len - used,
               "Deprecated alias: use 'gimbal-calib set-yaw-zero'.\r\n");
  }
  return pdFALSE;
}

static BaseType_t Command_SetGimbalLim(char *out_buffer, size_t len,
                                       const char *command_string) {
  (void)command_string;
  if (out_buffer == NULL) return pdFALSE;
  if (CLI_SavePitchMax(out_buffer, len)) {
    const size_t used = strlen(out_buffer);
    if (used < len)
      snprintf(out_buffer + used, len - used,
               "Deprecated alias: use 'gimbal-calib set-pitch-max'.\r\n");
  }
  return pdFALSE;
}

/*
static BaseType_t Command_XXX(char *out_buffer, size_t len,
                                           const char *command_string) {
  if (out_buffer == NULL) return pdFALSE;
  (void)command_string;
  len -= 1;

  static FiniteStateMachine_t fsm;
  switch (fsm.stage) {
    case 0:

      snprintf(out_buffer, len, "\r\nXXX.\r\n");


      fsm.stage++;
      return pdPASS;
    case 1:
      XXX();
      snprintf(out_buffer, len, "\r\nDone.");


      fsm.stage++;
      return pdPASS;

    default:
      snprintf(out_buffer, len, "\r\n");
      fsm.stage = 0;
      return pdFALSE;
  }
}
*/

/* Transport-only diagnostics; no referee commands are added. */
static BaseType_t Command_Uart(char *out_buffer, size_t len, const char *command_string) {
  BaseType_t plen=0;
  const char *p=FreeRTOS_CLIGetParameter(command_string,1,&plen);
  BSP_ConsoleStats_t st;
  if(!p || plen!=5 || memcmp(p,"stats",5)!=0){snprintf(out_buffer,len,"Usage: uart stats\r\n");return pdFALSE;}
  BSP_Console_GetStats(&st);
  snprintf(out_buffer,len,"UART1 / USART6 115200 8N1\r\nRX bytes=%lu dropped=%lu overflow=%lu errors=%lu restarts=%lu\r\nTX bytes=%lu complete=%lu errors=%lu\r\n",
    (unsigned long)st.rx_bytes,(unsigned long)st.rx_dropped,(unsigned long)st.rx_overflows,(unsigned long)st.rx_errors,(unsigned long)st.rx_restarts,
    (unsigned long)st.tx_bytes,(unsigned long)st.tx_ok,(unsigned long)st.tx_errors);
  return pdFALSE;
}
static BaseType_t Command_Ai(char *out_buffer, size_t len, const char *command_string) {
  BaseType_t plen=0;
  const char *p=FreeRTOS_CLIGetParameter(command_string,1,&plen);
  BSP_USB_Stats_t st; AI_LinkStats_t link;
  if(!p || plen!=6 || memcmp(p,"status",6)!=0){snprintf(out_buffer,len,"Usage: ai status\r\n");return pdFALSE;}
  BSP_USB_GetStats(&st); AI_GetLinkStats(&link);
  snprintf(out_buffer,len,"USB AI BENCH: %s (control isolated)\r\nRX bytes=%lu packets=%lu dropped=%lu overflow=%lu errors=%lu\r\nTX bytes=%lu accepted=%lu complete=%lu busy=%lu errors=%lu\r\nProtocol frames=%lu CRC rejects=%lu valid_recent=%u\r\n",
    st.configured?"CONFIGURED":"NOT CONFIGURED",(unsigned long)st.rx_bytes,(unsigned long)st.rx_packets,(unsigned long)st.rx_dropped,
    (unsigned long)st.rx_overflows,(unsigned long)st.rx_errors,(unsigned long)st.tx_bytes,(unsigned long)st.tx_ok,
    (unsigned long)st.tx_complete,(unsigned long)st.tx_busy,(unsigned long)st.tx_errors,
    (unsigned long)link.valid_frames,(unsigned long)link.crc_rejects,(unsigned)link.valid_recent);
  return pdFALSE;
}

static const CLI_Command_Definition_t command_table[] = {
    {"uart", "\r\nuart stats: UART1 transport diagnostics.\r\n", Command_Uart, 1},
    {"ai", "\r\nai status: USB bench link diagnostics.\r\n", Command_Ai, 1},
    {
        "endian",
        "\r\nendian:\r\n Endian experiment.\r\n\r\n",
        Command_Endian,
        0,
    },
    {
        "stats",
        "\r\nstats:\r\n Displays a table showing the state of "
        "FreeRTOS\r\n\r\n",
        Command_Stats,
        0,
    },
    {
        "config",
        "\r\nconfig:\r\n See 'config help'. \r\n\r\n",
        Command_Config,
        -1,
    },
    {
        "cali-gyro",
        "\r\ncali-gyro:\r\n Calibrate gyroscope. Remove zero offset.\r\n\r\n",
        Command_CaliGyro,
        0,
    },
    {
        "gimbal-calib",
        "\r\ngimbal-calib <help|status|set-yaw-zero|set-pitch-max|measure-pitch-travel>:\r\n"
        " Safe gimbal calibration workflow with fresh-CAN/stationary checks.\r\n\r\n",
        Command_GimbalCalib,
        -1,
    },
    {
        "set-mech-zero",
        "\r\nset-mech-zero (legacy):\r\n"
        " Saves ONLY the chassis-follow Yaw zero. Pitch/roll are not calibrated here.\r\n"
        " Prefer: gimbal-calib set-yaw-zero\r\n\r\n",
        Command_SetMechZero,
        0,
    },
    {
        "set-gimbal-limit",
        "\r\nset-gimbal-limit (legacy):\r\n"
        " Save Pitch UPPER software limit at the highest SAFE elevation.\r\n"
        " Prefer: gimbal-calib set-pitch-max\r\n\r\n",
        Command_SetGimbalLim,
        0,
    },
    /*
    {
        "xxx-xxx",
        "\r\nxxx-xxx:\r\n how to use. ",
        Command_XXX,
        1,
    },
    */
};

/* Private function --------------------------------------------------------- */
/* Exported functions ------------------------------------------------------- */

/**
 * \brief 命令行交互界面
 *
 * \param argument 未使用
 */
void Task_CLI(void *argument) {
  static ConsoleLine_t line;
  char *output = FreeRTOS_CLIGetOutputBuffer();
  const size_t num_commands = sizeof(command_table)/sizeof(command_table[0]);
  size_t j;
  (void)argument;
  for(j=0;j<num_commands;j++) FreeRTOS_CLIRegisterCommand(command_table+j);
  while(BSP_Console_Init()!=BSP_OK) osDelay(10);
  BSP_Console_Printf("%s",CLI_WELCOME_MESSAGE);
  BSP_Console_Printf("rm>");
  while(1) {
    uint8_t ch; int read; ConsoleLineEvent_t ev;
#ifdef DEBUG
    task_runtime.stack_water_mark.cli=osThreadGetStackSpace(osThreadGetId());
#endif
    read=BSP_Console_Read(&ch);
    if(read<0) {ConsoleLine_Gap(&line);continue;}
    if(read==0) {osDelay(1);continue;}
    ev=ConsoleLine_Feed(&line,ch);
    if(ev==CONSOLE_LINE_ECHO) BSP_Console_Printf("%c",(int)ch);
    else if(ev==CONSOLE_LINE_ERASE) BSP_Console_Printf("\b \b");
    else if(ev==CONSOLE_LINE_REJECT) BSP_Console_Printf("\r\nInput discarded (length, invalid byte or RX gap).\r\nrm>");
    else if(ev==CONSOLE_LINE_READY) {
      BSP_Console_Printf("\r\n");
      if(line.used) {
        BaseType_t processing;
        do {
          memset(output,0,configCOMMAND_INT_MAX_OUTPUT_SIZE);
          processing=FreeRTOS_CLIProcessCommand(line.text,output,configCOMMAND_INT_MAX_OUTPUT_SIZE);
          output[configCOMMAND_INT_MAX_OUTPUT_SIZE-1]=0;
          BSP_Console_Printf("%s",output);
        } while(processing!=pdFALSE);
      }
      ConsoleLine_Clear(&line);
      BSP_Console_Printf("rm>");
    }
  }
}
