/*
  AI / SP vision USB-CDC bridge.

  This file is intentionally limited to the vision communication layer.
  It matches sp_vision_25 io/gimbal/gimbal.hpp byte-for-byte.
*/

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <cmsis_os2.h>
#include <stdbool.h>
#include <stdint.h>

#include "component\ahrs.h"
#include "component\cmd.h"
#include "device\device.h"
#include "module\chassis.h"

/* SP -> C board: io::VisionToGimbal, 29 bytes. */
typedef struct __attribute__((packed)) {
  uint8_t head[2];          /* 'S', 'P' */
  uint8_t mode;             /* 0:disable, 1:control, 2:control + fire */
  float yaw;                /* rad, absolute world yaw */
  float yaw_vel;            /* rad/s */
  float yaw_acc;            /* rad/s^2 */
  float pitch;              /* rad, absolute world pitch */
  float pitch_vel;          /* rad/s */
  float pitch_acc;          /* rad/s^2 */
  uint16_t crc16;           /* SP CRC16, little endian on wire */
} AI_SP_VisionToGimbal_t;

/* C board -> SP: io::GimbalToVision, 63 bytes. */
typedef struct __attribute__((packed)) {
  uint8_t head[2];          /* 'S', 'P' */
  uint8_t mode;             /* 0:idle, 1:auto aim, 2:small buff, 3:big buff */
  float q[4];               /* W X Y Z */
  float yaw;                /* rad */
  float yaw_vel;            /* rad/s */
  float pitch;              /* rad */
  float pitch_vel;          /* rad/s */
  float bullet_speed;       /* m/s */
  uint16_t bullet_count;    /* rising edges of SP fire command */
  uint32_t sample_seq;      /* IMU姿态原始采样序号 */
  uint32_t sample_ms;       /* IMU姿态原始采样时刻，C板毫秒域 */
  float chassis_forward;    /* 云台水平系前向归一化实测速度 */
  float chassis_left;       /* 云台水平系左向归一化实测速度 */
  float chassis_wz;         /* 底盘归一化实测角速度 */
  uint16_t crc16;           /* SP CRC16, little endian on wire */
} AI_SP_GimbalToVision_t;

typedef char AI_SP_VisionToGimbal_SizeMustBe29[
    (sizeof(AI_SP_VisionToGimbal_t) == 29u) ? 1 : -1];
typedef char AI_SP_GimbalToVision_SizeMustBe63[
    (sizeof(AI_SP_GimbalToVision_t) == 63u) ? 1 : -1];

typedef struct {
  AI_SP_VisionToGimbal_t from_host;
  AI_SP_GimbalToVision_t to_host;

  CMD_AI_Status_t status;
  bool ai_online;

  /* Timestamp of the newest valid SP command, HAL_GetTick() domain. */
  uint32_t rx_tick_ms;

  /* Absolute-SP-command -> existing incremental CMD_Host_t bridge state. */
  bool target_synced;
  float commanded_yaw;
  float commanded_pitch;

  /* 视觉目标角速度前馈的低通状态，方向与SP绝对角坐标一致。 */
  bool feedforward_synced;
  float filtered_yaw_vel;
  float filtered_pitch_vel;

  bool last_fire_request;
  uint16_t fire_request_count;
  uint16_t fire_stable_count;
} AI_t;

typedef struct {
  uint32_t valid_frames;
  uint32_t crc_rejects;
  uint32_t last_valid_ms;
  bool valid_recent;
} AI_LinkStats_t;

int8_t AI_Init(AI_t *ai);
void AI_GetLinkStats(AI_LinkStats_t *out);

/* Poll and parse SP io::VisionToGimbal frames from USB CDC. */
void AI_PollUSB(AI_t *ai);

/* Update the mode sent to SP from the existing C-board AI state. */
void AI_SetStatus(AI_t *ai, CMD_AI_Status_t status);

/* Send one SP io::GimbalToVision frame. */
int8_t AI_SendSPState(AI_t *ai, const AHRS_Quaternion_t *quat,
                      const AHRS_Eulr_t *eulr, const AHRS_Gyro_t *gyro,
                      float bullet_speed, uint32_t sample_seq,
                      uint32_t sample_ms, const Chassis_Motion_t *motion);

/*
 * Convert the newest absolute SP target to the existing C-board incremental
 * CMD_Host_t interface.  Velocity and acceleration are used to extrapolate the
 * SP target to the current MCU tick; gimbal/PID code remains untouched.
 */
bool AI_BuildHostCommand(AI_t *ai, const AHRS_Eulr_t *eulr,
                         CMD_Host_t *cmd_host);

/* Drop target integration state after leaving host control / link loss. */
void AI_ResetControlSync(AI_t *ai);

#ifdef __cplusplus
}
#endif
