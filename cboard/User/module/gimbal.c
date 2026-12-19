/*
 * 云台模组
 */

/* Includes ----------------------------------------------------------------- */
#include "gimbal.h"

#include "bsp/mm.h"

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */
/* Private function  -------------------------------------------------------- */

/**
 * \brief 设置云台模式
 *
 * \param c 包含云台数据的结构体
 * \param mode 要设置的模式
 *
 * \return 函数运行结果
 */
/*
 * Pitch绝对角控制统一使用 -IMU_Pitch 作为反馈方向。
 * 限位估算、模式切换和PID必须全部使用同一坐标约定，
 * 否则会出现一侧提前触发软件限位、另一侧正常的非对称现象。
 */
static inline float Gimbal_GetPitchAbsFeedback(const Gimbal_t *g) {
  return -g->feedback.eulr.imu.pit;
}

static int8_t Gimbal_SetMode(Gimbal_t *g, CMD_GimbalMode_t mode) {
  if (g == NULL) return -1;
  if (mode == g->mode) return GIMBAL_OK;

  /* 切换模式后重置PID和滤波器，避免旧状态带入新模式。 */
  for (uint8_t i = 0; i < GIMBAL_PID_NUM; i++) {
    PID_Reset(g->pid + i);
  }
  for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++) {
    LowPassFilter2p_Reset(g->filter_out + i, 0.0f);
  }

  /*
   * 每次切换模式都从“当前位置”初始化目标，而不是只在RELAX->ABS时初始化Yaw。
   * 原代码没有初始化ABS模式的Pitch目标，切入ABS时Pitch目标会被清零，
   * 可能导致突然回零以及限位估算偏移。
   */
  AHRS_ResetEulr(&(g->setpoint.eulr));
  if (mode == GIMBAL_MODE_ABSOLUTE) {
    g->setpoint.eulr.yaw = g->feedback.eulr.imu.yaw;
    g->setpoint.eulr.pit = Gimbal_GetPitchAbsFeedback(g);
  } else if (mode == GIMBAL_MODE_RELATIVE) {
    g->setpoint.eulr.yaw = g->feedback.eulr.encoder.yaw;
    g->setpoint.eulr.pit = g->feedback.eulr.encoder.pit;
  }

  g->mode = mode;
  return GIMBAL_OK;
}

/* Exported functions ------------------------------------------------------- */

/**
 * \brief 初始化云台
 *
 * \param g 包含云台数据的结构体
 * \param param 包含云台参数的结构体指针
 * \param target_freq 任务预期的运行频率
 *
 * \return 函数运行结果
 */
int8_t Gimbal_Init(Gimbal_t *g, const Gimbal_Params_t *param, float limit_max,
                   float target_freq) {
  if (g == NULL) return -1;

  g->param = param;            /* 初始化参数 */
  g->mode = GIMBAL_MODE_RELAX; /* 设置默认模式 */

  /* 设置软件限位 */
  if (g->param->reverse.pit) CircleReverse(&limit_max);
  g->limit.min = g->limit.max = limit_max;
  CircleAdd(&(g->limit.min), -g->param->pitch_travel_rad, M_2PI);

  /* 初始化云台电机控制PID和LPF */
  PID_Init(&(g->pid[GIMBAL_PID_YAW_ANGLE_IDX]), KPID_MODE_NO_D, target_freq,
           &(g->param->pid[GIMBAL_PID_YAW_ANGLE_IDX]));
  PID_Init(&(g->pid[GIMBAL_PID_YAW_OMEGA_IDX]), KPID_MODE_CALC_D, target_freq,
           &(g->param->pid[GIMBAL_PID_YAW_OMEGA_IDX]));

  PID_Init(&(g->pid[GIMBAL_PID_PIT_ANGLE_IDX]), KPID_MODE_NO_D, target_freq,
           &(g->param->pid[GIMBAL_PID_PIT_ANGLE_IDX]));
  PID_Init(&(g->pid[GIMBAL_PID_PIT_OMEGA_IDX]), KPID_MODE_CALC_D, target_freq,
           &(g->param->pid[GIMBAL_PID_PIT_OMEGA_IDX]));

  for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++) {
    LowPassFilter2p_Init(g->filter_out + i, target_freq,
                         g->param->low_pass_cutoff_freq.out);
  }
  return 0;
}

/**
 * \brief 通过CAN设备更新云台反馈信息
 *
 * \param gimbal 云台
 * \param can CAN设备
 *
 * \return 函数运行结果
 */
int8_t Gimbal_UpdateFeedback(Gimbal_t *gimbal, const CAN_t *can) {
  if (gimbal == NULL) return -1;
  if (can == NULL) return -1;

  gimbal->feedback.eulr.encoder.yaw = can->motor.gimbal.named.yaw.rotor_angle;
  gimbal->feedback.eulr.encoder.pit = can->motor.gimbal.named.pit.rotor_angle;

  if (gimbal->param->reverse.yaw)
    CircleReverse(&(gimbal->feedback.eulr.encoder.yaw));
  if (gimbal->param->reverse.pit)
    CircleReverse(&(gimbal->feedback.eulr.encoder.pit));

  return 0;
}

/**
 * \brief 运行云台控制逻辑
 *
 * \param g 包含云台数据的结构体
 * \param fb 云台反馈信息
 * \param g_cmd 云台控制指令
 * \param dt_sec 两次调用的时间间隔
 *
 * \return 函数运行结果
 */
int8_t Gimbal_Control(Gimbal_t *g, CMD_GimbalCmd_t *g_cmd, uint32_t now) {
  if (g == NULL) return -1;
  if (g_cmd == NULL) return -1;

  /* 首次进入控制时不使用“从系统启动到现在”的超大dt。 */
  if (g->lask_wakeup == 0u)
    g->dt = 0.0f;
  else
    g->dt = (float)(now - g->lask_wakeup) / 1000.0f;
  g->lask_wakeup = now;

  Gimbal_SetMode(g, g_cmd->mode);

  /* yaw坐标正方向与遥控器操作逻辑相反 */
  g_cmd->delta_eulr.pit = -g_cmd->delta_eulr.pit;
  g_cmd->delta_eulr.yaw = -g_cmd->delta_eulr.yaw;

  /* 处理yaw控制命令 */
  CircleAdd(&(g->setpoint.eulr.yaw), g_cmd->delta_eulr.yaw, M_2PI);

  /* 处理Pitch控制命令和软件限位。 */
  if (g->mode == GIMBAL_MODE_ABSOLUTE) {
    const float pitch_feedback = Gimbal_GetPitchAbsFeedback(g);

    /*
     * 根据当前编码器位置和ABS角度误差，估算当前Pitch目标对应的编码器位置：
     *
     *   target_encoder = encoder + (pitch_setpoint - pitch_feedback)
     *
     * 这里必须与Pitch角度PID同样使用 -IMU_Pitch。
     * 原代码在限位估算中直接使用 +IMU_Pitch，与PID符号不一致，
     * 会让软件限位随Pitch姿态产生系统性偏移。
     */
    float target_encoder =
        g->feedback.eulr.encoder.pit + g->setpoint.eulr.pit - pitch_feedback;
    CircleAdd(&target_encoder, 0.0f, M_2PI);

    const float delta_max =
        CircleError(g->limit.max, target_encoder, M_2PI);
    const float delta_min =
        CircleError(g->limit.min, target_encoder, M_2PI);

    /* 正常机械行程小于PI时，应满足delta_min <= delta_max。 */
    if (delta_min <= delta_max) {
      Clip(&(g_cmd->delta_eulr.pit), delta_min, delta_max);
    } else {
      /*
       * 如果限位配置异常，不允许继续扩大Pitch目标。
       * 保守置零本周期Pitch增量，避免错误限位导致撞机械限位。
       */
      g_cmd->delta_eulr.pit = 0.0f;
    }

    g->setpoint.eulr.pit += g_cmd->delta_eulr.pit;
  } else if (g->mode == GIMBAL_MODE_RELATIVE) {
    /* RELATIVE当前未实现闭环输出，但保持目标累加语义一致。 */
    CircleAdd(&(g->setpoint.eulr.pit), g_cmd->delta_eulr.pit, M_2PI);
  }

  /* 重置输入指令，防止重复处理 */
  AHRS_ResetEulr(&(g_cmd->delta_eulr));

  /* 控制相关逻辑 */
  float yaw_omega_set_point, pit_omega_set_point;
  switch (g->mode) {
    case GIMBAL_MODE_RELAX:
      for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++) g->out[i] = 0.0f;
      break;

    case GIMBAL_MODE_ABSOLUTE:
      yaw_omega_set_point =
          PID_Calc(&(g->pid[GIMBAL_PID_YAW_ANGLE_IDX]), g->setpoint.eulr.yaw,
                   g->feedback.eulr.imu.yaw, 0.0f, g->dt);
      /*
       * 复合控制：目标角速度前馈 + 角度误差PID校正。
       * 前馈负责跟随运动趋势，PID负责消除静差和模型误差。
       */
      yaw_omega_set_point +=
          g->param->velocity_feedforward.yaw * g_cmd->omega_ff.yaw;
      if (g->param->omega_setpoint_limit > 0.0f)
        Clip(&yaw_omega_set_point, -g->param->omega_setpoint_limit,
             g->param->omega_setpoint_limit);
      g->out[GIMBAL_ACTR_YAW_IDX] =
          PID_Calc(&(g->pid[GIMBAL_PID_YAW_OMEGA_IDX]), yaw_omega_set_point,
                   g->feedback.gyro.z, 0.f, g->dt);

      pit_omega_set_point =
          PID_Calc(&(g->pid[GIMBAL_PID_PIT_ANGLE_IDX]), g->setpoint.eulr.pit,
                   Gimbal_GetPitchAbsFeedback(g), 0.0f, g->dt);
      pit_omega_set_point +=
          g->param->velocity_feedforward.pit * g_cmd->omega_ff.pit;
      if (g->param->omega_setpoint_limit > 0.0f)
        Clip(&pit_omega_set_point, -g->param->omega_setpoint_limit,
             g->param->omega_setpoint_limit);
      g->out[GIMBAL_ACTR_PIT_IDX] =
          PID_Calc(&(g->pid[GIMBAL_PID_PIT_OMEGA_IDX]), pit_omega_set_point,
                   g->feedback.gyro.x * -1, 0.f, g->dt);
//      pit_omega_set_point =
//          PID_Calc(&(g->pid[GIMBAL_PID_PIT_ANGLE_IDX]), g->setpoint.eulr.pit,
//                   g->feedback.eulr.imu.pit, 0.0f, g->dt);
//      g->out[GIMBAL_ACTR_PIT_IDX] =
//          PID_Calc(&(g->pid[GIMBAL_PID_PIT_OMEGA_IDX]), pit_omega_set_point,
//                   g->feedback.gyro.x, 0.f, g->dt);
      break;

    case GIMBAL_MODE_RELATIVE:
      for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++) g->out[i] = 0.0f;
      break;
  }

  /* 防止控制任务偶尔未收到新消息时重复使用上一周期视觉前馈。 */
  AHRS_ResetEulr(&(g_cmd->omega_ff));

  /* 输出滤波 */
  for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++)
    g->out[i] = LowPassFilter2p_Apply(g->filter_out + i, g->out[i]);

  /* 处理电机反装 */
  if (g->param->reverse.yaw)
    g->out[GIMBAL_ACTR_YAW_IDX] = -g->out[GIMBAL_ACTR_YAW_IDX];
  if (g->param->reverse.pit)
    g->out[GIMBAL_ACTR_PIT_IDX] = -g->out[GIMBAL_ACTR_PIT_IDX];

  if (g->out[GIMBAL_ACTR_YAW_IDX] < 0.f) {
    __NOP();
  }

  if (g->out[GIMBAL_ACTR_PIT_IDX] > 0.5f) {
    __NOP();
  }
  return 0;
}

/**
 * \brief 复制云台输出值
 *
 * \param s 包含云台数据的结构体
 * \param out CAN设备云台输出结构体
 */
void Gimbal_DumpOutput(Gimbal_t *g, CAN_GimbalOutput_t *out) {
  out->named.yaw = g->out[GIMBAL_ACTR_YAW_IDX];
  out->named.pit = g->out[GIMBAL_ACTR_PIT_IDX];
}

/**
 * \brief 清空输出值
 *
 * \param output 要清空的结构体
 */
void Gimbal_ResetOutput(CAN_GimbalOutput_t *output) {
  int i = 0;
  for (i = 0; i < 3; i++) {
    output->as_array[i] = 0.0f;
  }
}

/**
 * @brief 导出云台UI数据
 *
 * @param g 云台结构体
 * @param ui UI结构体
 */
void Gimbal_DumpUI(const Gimbal_t *g, Referee_GimbalUI_t *ui) {
  ui->mode = g->mode;
}
