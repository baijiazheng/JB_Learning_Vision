/*
 * 配置相关
 */

#include "config.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp/flash.h"

#define CONFIG_BASE_ADDRESS (ADDR_FLASH_SECTOR_11)

static bool Config_MagnScaleInvalid(float v) {
  return (v != v) || (v < 0.01f) || (v > 100.0f);
}

static bool Config_EncoderAngleInvalid(float v) {
  return (v != v) || (v < 0.0f) || (v > M_2PI);
}

static void Config_ValidateGimbalCalibration(Config_t *cfg) {
  if (cfg == NULL) return;

  /* 新板/擦除后的Flash可能是0xFF(NaN)。使用安全零值避免NaN进入控制环。 */
  if (Config_EncoderAngleInvalid(cfg->mech_zero.yaw)) cfg->mech_zero.yaw = 0.0f;
  if (Config_EncoderAngleInvalid(cfg->mech_zero.pit)) cfg->mech_zero.pit = 0.0f;
  if (Config_EncoderAngleInvalid(cfg->mech_zero.rol)) cfg->mech_zero.rol = 0.0f;
  if (Config_EncoderAngleInvalid(cfg->gimbal_limit)) cfg->gimbal_limit = 0.0f;
}

static void Config_ValidateIst8310Calibration(Config_t *cfg) {
  if (cfg == NULL) return;
  if (Config_MagnScaleInvalid(cfg->cali.ist8310.magn_scale.x) ||
      Config_MagnScaleInvalid(cfg->cali.ist8310.magn_scale.y) ||
      Config_MagnScaleInvalid(cfg->cali.ist8310.magn_scale.z)) {
    cfg->cali.ist8310.magn_offset.x = 0.0f;
    cfg->cali.ist8310.magn_offset.y = 0.0f;
    cfg->cali.ist8310.magn_offset.z = 0.0f;
    cfg->cali.ist8310.magn_scale.x = 1.0f;
    cfg->cali.ist8310.magn_scale.y = 1.0f;
    cfg->cali.ist8310.magn_scale.z = 1.0f;
  }
}

/* clang-format off */
#ifdef DEBUG
Config_RobotParam_t param_default = {
#else
static const Config_RobotParam_t param_default = {
#endif
  .model = ROBOT_MODEL_INFANTRY,

  .chassis = { /* 底盘模块参数 */
    .type = CHASSIS_TYPE_MECANUM,

    .motor_pid_param = {
      .k = 0.001f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 1.0f,
      .out_limit = 1.0f,
      .d_cutoff_freq = -1.0f,
      .range = -1.0f,
    },

    .follow_pid_param = {
      .k = 0.5f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 1.0f,
      .out_limit = 1.0f,
      .d_cutoff_freq = -1.0f,
      .range = M_2PI,
    },

    .low_pass_cutoff_freq = {
      .in = -1.0f,
      .out = -1.0f,
    },
		
		.reverse = {
			.yaw = false,
		},
		
  }, /* chassis */

  .gimbal = { /* 云台模块参数 */
    .pid = {
      {
        /* GIMBAL_PID_YAW_OMEGA_IDX */
        .k = 0.25f,
        .p = 1.0f,
        .i = 0.0f,
        .d = 0.0f,
        .i_limit = 1.0f,
        .out_limit = 1.0f,
        .d_cutoff_freq = -1.0f,
        .range = -1.0f,
      }, {
        /* GIMBAL_PID_YAW_ANGLE_IDX */
        .k = 12.0f,
        .p = 1.0f,
        .i = 0.0f,
        .d = 0.0f,
        .i_limit = 0.0f,
        .out_limit = 10.0f,
        .d_cutoff_freq = -1.0f,
        .range = M_2PI,
      }, {
        /* GIMBAL_PID_PIT_OMEGA_IDX */
        .k = 0.25f,
        .p = 1.0f,
        .i = 0.0f,
        .d = 0.0f,
        .i_limit = 1.0f,
        .out_limit = 1.0f,
        .d_cutoff_freq = -1.0f,
        .range = -1.0f,
      }, {
        /* GIMBAL_PID_PIT_ANGLE_IDX */
        .k = 2.0f,
        .p = 5.0f,
        .i = 2.5f,
        .d = 0.0f,
        .i_limit = 0.0f,
        .out_limit = 10.0f,
        .d_cutoff_freq = -1.0f,
        .range = M_2PI,
      },
    }, /* pid */

    /*
     * 四轮步兵视觉前馈初始值：Yaw承担主要横向跟随，Pitch更保守以抑制抖动。
     * 调试顺序：先只调速度内环PID，再逐步提高这里的增益。
     */
    .velocity_feedforward = {
      .yaw = 0.55f,
      .pit = 0.30f,
    },
    .omega_setpoint_limit = 10.0f,

    .pitch_travel_rad = 3.0f, /* Pitch上下软件限位之间的总机械行程(rad)，需按实车测量设置 */
    
    .low_pass_cutoff_freq = {
      .out = -1.0f,
      .gyro = 1000.0f,
    },

    .reverse = {
      .yaw = false,
      .pit = false,
    },
  }, /* gimbal */

  .shoot = { /* 射击模块参数 */
            
    .fric_pid_param = {
      .k = 0.001f,
      .p = 1.0f,
      .i = 0.2f,
      .d = 0.01f,
      .i_limit = 0.5f,
      .out_limit = 0.5f,
      .d_cutoff_freq = -1.0f,
    },
    /* 拨弹位置外环：角度误差(rad) -> M2006目标转速(RPM)。
     * 注意：这里的out_limit已经不是电流，而是“最大目标RPM”。 */
    .trig_pid_param = {
      .k = 5000.0f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 0.0f,
      .out_limit = 4500.0f,
      .d_cutoff_freq = -1.0f,
      .range = M_2PI,
    },
    /* 拨弹速度内环：M2006目标RPM -> 归一化电流。
     * 0.70最终对应CAN电流指令约7000/10000。先用P环保证稳定，
     * 如果后续确认无振荡但负载下跟速偏软，再小幅增加k，不建议先加I。 */
    .trig_speed_pid_param = {
      .k = 0.00030f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 0.0f,
      .out_limit = 0.70f,
      .d_cutoff_freq = -1.0f,
      .range = -1.0f,
    },
    .low_pass_cutoff_freq = {
      .in = {
        .fric = -1.0f,
        .trig = 60.0f, /* M2006速度反馈低通，单位Hz */
      },
      .out = {
        .fric = -1.0f,
        .trig = -1.0f, /* 电流输出不额外滤波，减少内环相位滞后 */
      },
    },
    .num_trig_tooth = 8.0f,
    .trig_gear_ratio = 36.0f,
    .trig_angle_deadband = 0.015f, /* 约0.86°输出轴死区，抑制齿隙抖动 */
    .trig_stop_rpm = 50.0f,       /* 进入死区且低于50RPM后彻底置零电流 */
    .fric_radius = 0.03f,
    .cover_open_duty = 0.10f,
    .cover_close_duty = 0.050f,
    .model = SHOOT_MODEL_17MM,
    .bullet_speed = 18.f,
    .min_shoot_delay = (uint32_t)(1000.0f / 10.0f),
  }, /* shoot */

  .can = {
    .chassis = BSP_CAN_1,
    .gimbal = BSP_CAN_2,
    .shoot = BSP_CAN_2,      
    .cap = BSP_CAN_1,
    }, /* can */
}; /* param_default */

static const Config_RobotParam_t param_hero = {
  .model = ROBOT_MODEL_HERO,

  .chassis = { /* 底盘模块参数 */
    .type = CHASSIS_TYPE_MECANUM,

    .motor_pid_param = {
      .k = 0.0011f,
      .p = 1.0f,
      .i = 0.001f,
      .d = 0.0f,
      .i_limit = 1.0f,
      .out_limit = 1.0f,
      .d_cutoff_freq = -1.0f,
      .range = -1.0f,
    },

    .follow_pid_param = {
      .k = 0.5f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 1.0f,
      .out_limit = 1.0f,
      .d_cutoff_freq = -1.0f,
      .range = M_2PI,
    },

    .low_pass_cutoff_freq = {
      .in = -1.0f,
      .out = -1.0f,
    },
		
		.reverse = {
			.yaw = true,
		},
  }, /* chassis */

  .gimbal = { /* 云台模块参数 */
//    .pid = {
//      {
//        /* GIMBAL_PID_YAW_OMEGA_IDX */
//        .k = 0.45f,
//        .p = 1.0f,
//        .i = 6.0f,
//        .d = 0.0008f,
//        .i_limit = 1.0f,
//        .out_limit = 1.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = -1.0f,
//      }, {
//        /* GIMBAL_PID_YAW_ANGLE_IDX */
//        .k = 20.0f,
//        .p = 1.0f,
//        .i = 0.0f,
//        .d = 0.0f,
//        .i_limit = 0.0f,
//        .out_limit = 10.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = M_2PI,
//      }, {
//        /* GIMBAL_PID_PIT_OMEGA_IDX */
//        .k = 0.25f,
//        .p = 1.0f,
//        .i = 0.0f,
//        .d = 0.0f,
//        .i_limit = 1.0f,
//        .out_limit = 1.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = -1.0f,
//      }, {
//        /* GIMBAL_PID_PIT_ANGLE_IDX */
//        .k = 12.0f,
//        .p = 1.0f,
//        .i = 0.0f,
//        .d = 0.0f,
//        .i_limit = 0.0f,
//        .out_limit = 10.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = M_2PI,
//      },
//    }, /* pid */

    .pid = {
      {
//        /* GIMBAL_PID_YAW_OMEGA_IDX */
//        .k = 0.25f,
//        .p = 1.0f,
//        .i = 1.0f,
//        .d = 0.0f,
//        .i_limit = 1.0f,
//        .out_limit = 1.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = -1.0f,
//      }, {
//        /* GIMBAL_PID_YAW_ANGLE_IDX */
//        .k = 12.0f,
//        .p = 1.0f,
//        .i = 0.0f,
//        .d = 0.05f,
//        .i_limit = 0.0f,
//        .out_limit = 10.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = M_2PI,
				/* GIMBAL_PID_YAW_OMEGA_IDX */
        .k = 0.24f,
        .p = 1.0f,
        .i = 0.5f,
        .d = 0.0f,
        .i_limit = 1.0f,
        .out_limit = 1.0f,
        .d_cutoff_freq = -1.0f,
        .range = -1.0f,
      }, {
        /* GIMBAL_PID_YAW_ANGLE_IDX */
        .k = 10.0f,
        .p = 1.0f,
        .i = 0.0f,
        .d = 0.05f,
        .i_limit = 0.0f,
        .out_limit = 10.0f,
        .d_cutoff_freq = -1.0f,
        .range = M_2PI,
      }, {
//        /* GIMBAL_PID_PIT_OMEGA_IDX */
//        .k = 0.35f,
//        .p = 1.0f,
//        .i = 0.f,
//        .d = 0.003f,
//        .i_limit = 1.0f,
//        .out_limit = 1.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = -1.0f,
//      }, {
//        /* GIMBAL_PID_PIT_ANGLE_IDX */
//        .k = 15.0f,
//        .p = 1.0f,
//        .i = 0.0f,
//        .d = 0.0f,
//        .i_limit = 0.0f,
//        .out_limit = 10.0f,
//        .d_cutoff_freq = -1.0f,
//        .range = M_2PI,
				/* GIMBAL_PID_PIT_OMEGA_IDX */
        .k = 0.25f,
        .p = 1.0f,
        .i = 0.0f,
        .d = 0.0f,
        .i_limit = 1.0f,
        .out_limit = 1.0f,
        .d_cutoff_freq = -1.0f,
        .range = -1.0f,
      }, {
        /* GIMBAL_PID_PIT_ANGLE_IDX */
        .k = 2.0f,
        .p = 5.0f,
        .i = 2.5f,
        .d = 0.0f,
        .i_limit = 0.0f,
        .out_limit = 10.0f,
        .d_cutoff_freq = -1.0f,
        .range = M_2PI,
      },
    }, /* pid */

		.pitch_travel_rad = 1.07f, /* Pitch上下软件限位之间的总机械行程(rad) */
    
    .low_pass_cutoff_freq = {
      .out = -1.0f,
      .gyro = 1000.0f,
    },

    .reverse = {
      .yaw = true,
      .pit = false,
//			.pit = true,
    },
  }, /* gimbal */

  .shoot = { /* 射击模块参数 */
            
    .fric_pid_param = {
      .k = 0.001f,
      .p = 1.0f,
      .i = 0.2f,
      .d = 0.01f,
      .i_limit = 0.5f,
      .out_limit = 0.5f,
      .d_cutoff_freq = -1.0f,
    },
    /* Hero同样使用拨弹串级控制。位置外环输出单位为RPM。 */
    .trig_pid_param = {
      .k = 4500.0f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 0.0f,
      .out_limit = 4000.0f,
      .d_cutoff_freq = -1.0f,
      .range = M_2PI,
    },
    /* Hero拨弹速度内环：RPM -> 归一化电流。 */
    .trig_speed_pid_param = {
      .k = 0.00030f,
      .p = 1.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 0.0f,
      .out_limit = 0.70f,
      .d_cutoff_freq = -1.0f,
      .range = -1.0f,
    },
    .low_pass_cutoff_freq = {
      .in = {
        .fric = -1.0f,
        .trig = 60.0f, /* M2006速度反馈低通，单位Hz */
      },
      .out = {
        .fric = -1.0f,
        .trig = -1.0f, /* 电流输出不额外滤波，减少内环相位滞后 */
      },
    },
    .num_trig_tooth = 8.0f,
    .trig_gear_ratio = 3591.0f / 187.0f,
    .trig_angle_deadband = 0.015f, /* 约0.86°输出轴死区 */
    .trig_stop_rpm = 50.0f,
    .fric_radius = 0.03f,
    .cover_open_duty = 0.125f,
    .cover_close_duty = 0.075f,
    .model = SHOOT_MODEL_42MM,
    .bullet_speed = 16.0f,
    .min_shoot_delay = (uint32_t)(1000.0f / 10.0f),
  }, /* shoot */

  .can = {
    .chassis = BSP_CAN_1,
    .gimbal = BSP_CAN_2,
    .shoot = BSP_CAN_2,      
    .cap = BSP_CAN_1,
    }, /* can */
}; /* param_hero */      

/* static const Config_RobotParam_t param_xxx; */

static const Config_PilotCfg_t cfg_qs = {
  .param = {
		.sens_mouse = 0.06f,
		.sens_rc = 6.0f,
    .map = {
      .key_map[CMD_BEHAVIOR_FORE] = {CMD_ACTIVE_PRESSED, CMD_KEY_W},
      .key_map[CMD_BEHAVIOR_BACK] = {CMD_ACTIVE_PRESSED, CMD_KEY_S},
      .key_map[CMD_BEHAVIOR_LEFT] = {CMD_ACTIVE_PRESSED, CMD_KEY_A},
      .key_map[CMD_BEHAVIOR_RIGHT] = {CMD_ACTIVE_PRESSED, CMD_KEY_D},
      .key_map[CMD_BEHAVIOR_ACCELERATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_SHIFT},
      .key_map[CMD_BEHAVIOR_DECELEBRATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_CTRL},
      .key_map[CMD_BEHAVIOR_FIRE] = {CMD_ACTIVE_PRESSED, CMD_L_CLICK},
      .key_map[CMD_BEHAVIOR_FIRE_MODE] = {CMD_ACTIVE_PRESSING, CMD_R_CLICK},
      .key_map[CMD_BEHAVIOR_FOLLOWGIMBAL35] = {CMD_ACTIVE_PRESSING, CMD_KEY_E},
      .key_map[CMD_BEHAVIOR_OPENCOVER] =  {CMD_ACTIVE_PRESSING, CMD_KEY_F},
      .key_map[CMD_BEHAVIOR_REVTRIG] = {CMD_ACTIVE_PRESSING, CMD_KEY_R},
      .key_map[CMD_BEHAVIOR_ROTOR] = {CMD_ACTIVE_PRESSING, CMD_KEY_G},
      ///////////////////////////////////////////V按键是开启视觉，B是打符模式，只适合7V7
      .key_map[CMD_BEHAVIOR_AUTOAIM]        = {CMD_ACTIVE_PRESSING, CMD_KEY_V},
      .key_map[CMD_BEHAVIOR_BUFF]           = {CMD_ACTIVE_PRESSING, CMD_KEY_B},
    },
    .move = {
      .move_sense = 1.6f,
      .move_fast_sense = 2.4f,
      .move_slow_sense = 0.8f,		
    },
    .screen = {
      .height = 1080,
      .width = 1920,
    },
  },
};

static const Config_PilotCfg_t cfg_zyma = {
  .param = {
		.sens_mouse = 0.06f,
		.sens_rc = 6.0f,
    .map = {
      .key_map[CMD_BEHAVIOR_FORE] = {CMD_ACTIVE_PRESSED, CMD_KEY_W},
      .key_map[CMD_BEHAVIOR_BACK] = {CMD_ACTIVE_PRESSED, CMD_KEY_S},
      .key_map[CMD_BEHAVIOR_LEFT] = {CMD_ACTIVE_PRESSED, CMD_KEY_A},
      .key_map[CMD_BEHAVIOR_RIGHT] = {CMD_ACTIVE_PRESSED, CMD_KEY_D},
      .key_map[CMD_BEHAVIOR_ACCELERATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_SHIFT},
      .key_map[CMD_BEHAVIOR_DECELEBRATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_CTRL},
      .key_map[CMD_BEHAVIOR_FIRE] = {CMD_ACTIVE_PRESSED, CMD_L_CLICK},
      .key_map[CMD_BEHAVIOR_FIRE_MODE] = {CMD_ACTIVE_PRESSING, CMD_R_CLICK},
      .key_map[CMD_BEHAVIOR_FOLLOWGIMBAL35] = {CMD_ACTIVE_PRESSING, CMD_KEY_E},
      .key_map[CMD_BEHAVIOR_OPENCOVER] =  {CMD_ACTIVE_PRESSING, CMD_KEY_F},
      .key_map[CMD_BEHAVIOR_REVTRIG] = {CMD_ACTIVE_PRESSING, CMD_KEY_R},
      .key_map[CMD_BEHAVIOR_ROTOR] = {CMD_ACTIVE_PRESSING, CMD_KEY_G},
      ///////////////////////////////////////////V按键是开启视觉，B是打符模式，只适合7V7
      .key_map[CMD_BEHAVIOR_AUTOAIM]        = {CMD_ACTIVE_PRESSING, CMD_KEY_V},
      .key_map[CMD_BEHAVIOR_BUFF]           = {CMD_ACTIVE_PRESSING, CMD_KEY_B},
    },
    .move = {
      .move_sense = 1.6f,
      .move_fast_sense = 2.4f,
      .move_slow_sense = 1.6f,		
    },       
  },
};

/* static const Config_PilotCfg_t cfg_xx; */

/* clang-format on */

static const Config_RobotParamMap_t robot_param_map[] = {
    {"default", &param_default},
    {"infantry", &param_default},
    {"hero", &param_hero},
    // {"engineer", &param_engineer},
    // {"drone", &param_drone},
    // {"sentry", &param_sentry},
    /* {"xxx", &param_xxx}, */
    {NULL, NULL},
};

static const Config_PilotCfgMap_t pilot_cfg_map[] = {
    {"qs", &cfg_qs},
    {"zyma", &cfg_zyma},
    /* {"xx", &cfg_xx}, */
    {NULL, NULL},
};

/**
 * \brief 从Flash读取配置信息
 *
 * \param cfg 配置信息
 */
void Config_Get(Config_t *cfg) {
  BSP_Flash_ReadBytes(CONFIG_BASE_ADDRESS, (uint8_t *)cfg, sizeof(*cfg));

  /* Flash擦除态可能没有字符串结尾。先强制终止，避免strcmp越界读取。 */
  cfg->robot_param_name[sizeof(cfg->robot_param_name) - 1u] = '\0';
  cfg->pilot_cfg_name[sizeof(cfg->pilot_cfg_name) - 1u] = '\0';

  Config_ValidateIst8310Calibration(cfg);
  Config_ValidateGimbalCalibration(cfg);
  cfg->pilot_cfg = Config_GetPilotCfg(cfg->pilot_cfg_name);
  cfg->robot_param = Config_GetRobotParam(cfg->robot_param_name);
  /* 防止第一次烧写后访问NULL指针 */
  if (cfg->robot_param == NULL) cfg->robot_param = &param_default;
  if (cfg->pilot_cfg == NULL) cfg->pilot_cfg = &cfg_qs;
}

/**
 * \brief 将配置信息写入Flash
 *
 * \param cfg 配置信息
 */
void Config_Set(Config_t *cfg) {
  if (cfg == NULL) return;

  /*
   * robot_param/pilot_cfg是运行期指针，启动时会根据name重新映射。
   * 不把链接地址写进Flash，避免固件重新链接后留下无意义的旧指针值。
   */
  Config_t stored = *cfg;
  stored.robot_param = NULL;
  stored.pilot_cfg = NULL;
  stored.robot_param_name[sizeof(stored.robot_param_name) - 1u] = '\0';
  stored.pilot_cfg_name[sizeof(stored.pilot_cfg_name) - 1u] = '\0';

  osKernelLock();
  BSP_Flash_EraseSector(11);
  BSP_Flash_WriteBytes(CONFIG_BASE_ADDRESS, (uint8_t *)&stored, sizeof(stored));
  osKernelUnlock();
}

/**
 * @brief 通过机器人参数名称获取机器人参数的指针
 *
 * @param robot_param_name 机器人参数名称
 * @return const Config_RobotParam_t* 机器人参数的指针
 */
const Config_RobotParam_t *Config_GetRobotParam(const char *robot_param_name) {
  if (robot_param_name == NULL) return NULL;
  for (size_t j = 0; robot_param_map[j].name != NULL; j++) {
    if (strcmp(robot_param_map[j].name, robot_param_name) == 0) {
      return robot_param_map[j].param;
    }
  }
  return NULL; /* No match. */
}

/**
 * @brief 通过操作手配置名称获取操作手配置的指针
 *
 * @param pilot_cfg_name 操作手配置名称
 * @return const Config_PilotCfg_t* 操作手配置的指针
 */
const Config_PilotCfg_t *Config_GetPilotCfg(const char *pilot_cfg_name) {
  if (pilot_cfg_name == NULL) return NULL;
  for (size_t j = 0; pilot_cfg_map[j].name != NULL; j++) {
    if (strcmp(pilot_cfg_map[j].name, pilot_cfg_name) == 0) {
      return pilot_cfg_map[j].param;
    }
  }
  return NULL; /* No match. */
}

const Config_PilotCfgMap_t *Config_GetPilotNameMap(void) {
  return pilot_cfg_map;
}

const Config_RobotParamMap_t *Config_GetRobotNameMap(void) {
  return robot_param_map;
}
