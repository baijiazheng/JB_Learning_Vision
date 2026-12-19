/*
  SP vision USB-CDC bridge for DJI C board.

  Wire protocol is intentionally identical to:
    sp_vision_25/io/gimbal/gimbal.hpp
      - GimbalToVision  : C board -> Jetson, 63 bytes
      - VisionToGimbal  : Jetson -> C board, 29 bytes

  No gimbal PID, motor, CAN, IMU fusion, referee or shooting module is changed.
*/

#include "ai.h"

#include <math.h>
#include <string.h>

#include "bsp/usb.h"
#include "component/crc16.h"
#include "component/user_math.h"
#include "stm32f4xx_hal.h"

#define AI_SP_RX_TIMEOUT_MS (150u)
#define AI_SP_PARTIAL_TIMEOUT_MS (100u)
#define AI_SP_EXTRAPOLATE_MAX_SEC (0.050f)

/*
 * 旧版SP已经下发MPC轨迹的目标角速度/角加速度。这里对目标角速度做
 * 轻量低通和限幅，再交给C板角速度环作为前馈，不改变29字节协议。
 */
#define AI_SP_FF_FILTER_ALPHA (0.20f)
#define AI_SP_MAX_YAW_FF_RAD_S (6.0f)
#define AI_SP_MAX_PITCH_FF_RAD_S (4.0f)

/* Limit one incremental update to avoid a bad first frame causing a huge jump. */
#define AI_SP_MAX_YAW_STEP_RAD (0.35f)
#define AI_SP_MAX_PITCH_STEP_RAD (0.20f)

/* 只限制拨弹，不影响云台连续控制；阈值故意比视觉端略宽。 */
#define AI_SP_FIRE_YAW_ERROR_RAD (0.020f)
#define AI_SP_FIRE_PITCH_ERROR_RAD (0.025f)
#define AI_SP_FIRE_MAX_AGE_MS (60u)
#define AI_SP_FIRE_STABLE_CYCLES (5u)

static uint8_t rx_chunk[256];
static uint8_t rx_frame[sizeof(AI_SP_VisionToGimbal_t)];
static size_t rx_used;
static uint32_t usb_epoch;
static uint32_t last_rx_byte_ms;
static bool inited;
static AI_LinkStats_t link_stats;

static uint8_t AI_SP_ModeFromStatus(CMD_AI_Status_t status) {
  switch (status) {
    case AI_STATUS_AUTOAIM:
      return 1u;
    case AI_STATUS_HITSWITCH:
      /* The C-board state has one buff mode; SP mode 2 is used by default. */
      return 2u;
    case AI_STATUS_AUTOMATIC:
      /* Current SP build uses armor auto-aim for this state. */
      return 1u;
    case AI_STATUS_STOP:
    default:
      return 0u;
  }
}

static bool AI_SP_FiniteCommand(const AI_SP_VisionToGimbal_t *f) {
  return isfinite(f->yaw) && isfinite(f->yaw_vel) && isfinite(f->yaw_acc) &&
         isfinite(f->pitch) && isfinite(f->pitch_vel) &&
         isfinite(f->pitch_acc);
}

static bool AI_SP_ValidRxFrame(const uint8_t *raw) {
  AI_SP_VisionToGimbal_t f;
  memcpy(&f, raw, sizeof(f));

  if (f.head[0] != (uint8_t)'S' || f.head[1] != (uint8_t)'P') return false;
  if (f.mode > 2u) return false;
  if (!AI_SP_FiniteCommand(&f)) return false;
  return CRC16_Verify(raw, sizeof(f));
}

static void AI_SP_ResetParser(void) { rx_used = 0u; }

/* Keep a possible trailing "SP" prefix after a corrupt frame. */
static void AI_SP_ResyncAfterReject(void) {
  size_t i;
  for (i = 1u; i + 1u < sizeof(rx_frame); ++i) {
    if (rx_frame[i] == (uint8_t)'S' &&
        rx_frame[i + 1u] == (uint8_t)'P') {
      size_t keep = sizeof(rx_frame) - i;
      memmove(rx_frame, rx_frame + i, keep);
      rx_used = keep;
      return;
    }
  }
  if (rx_frame[sizeof(rx_frame) - 1u] == (uint8_t)'S') {
    rx_frame[0] = (uint8_t)'S';
    rx_used = 1u;
  } else {
    rx_used = 0u;
  }
}

static bool AI_SP_FeedByte(AI_t *ai, uint8_t byte) {
  if (rx_used == 0u) {
    if (byte == (uint8_t)'S') {
      rx_frame[0] = byte;
      rx_used = 1u;
    }
    return false;
  }

  if (rx_used == 1u) {
    if (byte == (uint8_t)'P') {
      rx_frame[1] = byte;
      rx_used = 2u;
    } else if (byte == (uint8_t)'S') {
      rx_frame[0] = byte;
      rx_used = 1u;
    } else {
      rx_used = 0u;
    }
    return false;
  }

  rx_frame[rx_used++] = byte;
  if (rx_used < sizeof(rx_frame)) return false;

  if (!AI_SP_ValidRxFrame(rx_frame)) {
    ++link_stats.crc_rejects;
    AI_SP_ResyncAfterReject();
    return false;
  }

  {
    AI_SP_VisionToGimbal_t next;
    bool fire;
    memcpy(&next, rx_frame, sizeof(next));
    fire = (next.mode == 2u);
    if (fire && !ai->last_fire_request) ++ai->fire_request_count;
    ai->last_fire_request = fire;
    ai->from_host = next;
  }

  ai->rx_tick_ms = HAL_GetTick();
  ai->ai_online = true;
  link_stats.last_valid_ms = ai->rx_tick_ms;
  link_stats.valid_recent = true;
  ++link_stats.valid_frames;
  rx_used = 0u;
  return true;
}

int8_t AI_Init(AI_t *ai) {
  BSP_USB_Stats_t usb;
  if (ai == NULL) return DEVICE_ERR_NULL;
  if (inited) return DEVICE_ERR_INITED;

  memset(ai, 0, sizeof(*ai));
  memset(&link_stats, 0, sizeof(link_stats));
  AI_SP_ResetParser();

  ai->status = AI_STATUS_STOP;
  ai->to_host.head[0] = (uint8_t)'S';
  ai->to_host.head[1] = (uint8_t)'P';

  BSP_USB_GetStats(&usb);
  usb_epoch = usb.epoch;
  inited = true;
  return DEVICE_OK;
}

void AI_GetLinkStats(AI_LinkStats_t *out) {
  if (out != NULL) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = link_stats;
    __set_PRIMASK(primask);
  }
}

void AI_ResetControlSync(AI_t *ai) {
  if (ai == NULL) return;
  ai->target_synced = false;
  ai->feedforward_synced = false;
  ai->filtered_yaw_vel = 0.0f;
  ai->filtered_pitch_vel = 0.0f;
  ai->fire_stable_count = 0u;
}

void AI_PollUSB(AI_t *ai) {
  BSP_USB_Stats_t usb;
  uint32_t now;
  uint32_t epoch;
  size_t n;
  size_t i;

  if (!inited || ai == NULL) return;

  now = HAL_GetTick();
  n = BSP_USB_Read(rx_chunk, sizeof(rx_chunk), &epoch);

  if (epoch != usb_epoch ||
      (rx_used != 0u && (uint32_t)(now - last_rx_byte_ms) >
                            AI_SP_PARTIAL_TIMEOUT_MS)) {
    usb_epoch = epoch;
    AI_SP_ResetParser();
    ai->ai_online = false;
    ai->last_fire_request = false;
    AI_ResetControlSync(ai);
  }

  if (n != 0u) last_rx_byte_ms = now;
  for (i = 0u; i < n; ++i) (void)AI_SP_FeedByte(ai, rx_chunk[i]);

  BSP_USB_GetStats(&usb);
  if (!usb.configured || usb.epoch != usb_epoch ||
      (ai->ai_online &&
       (uint32_t)(now - link_stats.last_valid_ms) > AI_SP_RX_TIMEOUT_MS)) {
    ai->ai_online = false;
    ai->last_fire_request = false;
    link_stats.valid_recent = false;
    AI_SP_ResetParser();
    AI_ResetControlSync(ai);
  }
}

void AI_SetStatus(AI_t *ai, CMD_AI_Status_t status) {
  if (ai == NULL) return;
  ai->status = status;
}

int8_t AI_SendSPState(AI_t *ai, const AHRS_Quaternion_t *quat,
                      const AHRS_Eulr_t *eulr, const AHRS_Gyro_t *gyro,
                      float bullet_speed, uint32_t sample_seq,
                      uint32_t sample_ms, const Chassis_Motion_t *motion) {
  float norm;

  if (ai == NULL || quat == NULL || eulr == NULL || gyro == NULL)
    return DEVICE_ERR_NULL;

  norm = quat->q0 * quat->q0 + quat->q1 * quat->q1 + quat->q2 * quat->q2 +
         quat->q3 * quat->q3;
  if (!isfinite(norm) || norm < 0.8f || norm > 1.2f ||
      !isfinite(eulr->yaw) || !isfinite(eulr->pit) ||
      !isfinite(gyro->x) || !isfinite(gyro->z) ||
      !isfinite(bullet_speed))
    return DEVICE_ERR;

  ai->to_host.head[0] = (uint8_t)'S';
  ai->to_host.head[1] = (uint8_t)'P';
  ai->to_host.mode = AI_SP_ModeFromStatus(ai->status);

  /* SP expects WXYZ. */
  ai->to_host.q[0] = quat->q0;
  ai->to_host.q[1] = quat->q1;
  ai->to_host.q[2] = quat->q2;
  ai->to_host.q[3] = quat->q3;

  /* Match the coordinates used by the existing absolute gimbal controller. */
  ai->to_host.yaw = eulr->yaw;
  ai->to_host.yaw_vel = gyro->z;
  ai->to_host.pitch = -eulr->pit;
  ai->to_host.pitch_vel = -gyro->x;

  ai->to_host.bullet_speed = bullet_speed;
  ai->to_host.bullet_count = ai->fire_request_count;
  ai->to_host.sample_seq = sample_seq;
  ai->to_host.sample_ms = sample_ms;
  ai->to_host.chassis_forward = motion != NULL ? motion->forward_norm : 0.0f;
  ai->to_host.chassis_left = motion != NULL ? motion->left_norm : 0.0f;
  ai->to_host.chassis_wz = motion != NULL ? motion->wz_norm : 0.0f;
  ai->to_host.crc16 = CRC16_Calc(
      (const uint8_t *)&ai->to_host,
      sizeof(ai->to_host) - sizeof(ai->to_host.crc16), CRC16_INIT);

  return BSP_USB_TryWrite((const uint8_t *)&ai->to_host,
                          sizeof(ai->to_host)) == BSP_OK
             ? DEVICE_OK
             : DEVICE_ERR;
}

bool AI_BuildHostCommand(AI_t *ai, const AHRS_Eulr_t *eulr,
                         CMD_Host_t *cmd_host) {
  uint32_t now;
  uint32_t age_ms;
  float dt;
  float target_yaw;
  float target_pitch;
  float delta_yaw;
  float delta_pitch;
  float current_yaw;
  float current_pitch;
  float raw_yaw_vel;
  float raw_pitch_vel;

  if (ai == NULL || eulr == NULL || cmd_host == NULL) return false;
  memset(cmd_host, 0, sizeof(*cmd_host));

  if (!ai->ai_online) {
    AI_ResetControlSync(ai);
    return false;
  }

  now = HAL_GetTick();
  age_ms = (uint32_t)(now - ai->rx_tick_ms);
  if (age_ms > AI_SP_RX_TIMEOUT_MS) {
    ai->ai_online = false;
    AI_ResetControlSync(ai);
    return false;
  }

  /* SP mode 0 explicitly disables host control output. */
  if (ai->from_host.mode == 0u) {
    AI_ResetControlSync(ai);
    return true;
  }

  dt = (float)age_ms * 0.001f;
  if (dt > AI_SP_EXTRAPOLATE_MAX_SEC) dt = AI_SP_EXTRAPOLATE_MAX_SEC;

  /* Use all three MPC terms to advance the target to the current MCU tick. */
  target_yaw = ai->from_host.yaw + ai->from_host.yaw_vel * dt +
               0.5f * ai->from_host.yaw_acc * dt * dt;
  target_pitch = ai->from_host.pitch + ai->from_host.pitch_vel * dt +
                 0.5f * ai->from_host.pitch_acc * dt * dt;

  /* 将收到轨迹的目标角速度推进到当前MCU时刻。 */
  raw_yaw_vel = ai->from_host.yaw_vel + ai->from_host.yaw_acc * dt;
  raw_pitch_vel = ai->from_host.pitch_vel + ai->from_host.pitch_acc * dt;
  Clip(&raw_yaw_vel, -AI_SP_MAX_YAW_FF_RAD_S, AI_SP_MAX_YAW_FF_RAD_S);
  Clip(&raw_pitch_vel, -AI_SP_MAX_PITCH_FF_RAD_S,
       AI_SP_MAX_PITCH_FF_RAD_S);

  if (!ai->feedforward_synced) {
    /* 从0平滑接入，避免刚进入自瞄时速度前馈产生阶跃。 */
    ai->filtered_yaw_vel = 0.0f;
    ai->filtered_pitch_vel = 0.0f;
    ai->feedforward_synced = true;
  }
  ai->filtered_yaw_vel +=
      AI_SP_FF_FILTER_ALPHA * (raw_yaw_vel - ai->filtered_yaw_vel);
  ai->filtered_pitch_vel +=
      AI_SP_FF_FILTER_ALPHA * (raw_pitch_vel - ai->filtered_pitch_vel);

  current_yaw = eulr->yaw;
  current_pitch = -eulr->pit;

  if (!ai->target_synced) {
    ai->commanded_yaw = current_yaw;
    ai->commanded_pitch = current_pitch;
    ai->target_synced = true;
  }

  delta_yaw = CircleError(target_yaw, ai->commanded_yaw, M_2PI);
  delta_pitch = target_pitch - ai->commanded_pitch;

  Clip(&delta_yaw, -AI_SP_MAX_YAW_STEP_RAD, AI_SP_MAX_YAW_STEP_RAD);
  Clip(&delta_pitch, -AI_SP_MAX_PITCH_STEP_RAD, AI_SP_MAX_PITCH_STEP_RAD);

  /*
   * Existing Gimbal_Control() negates host yaw/pitch delta before accumulating
   * it into its absolute setpoint, hence the minus signs here.
   */
  cmd_host->gimbal_delta.yaw = -delta_yaw;
  cmd_host->gimbal_delta.pit = -delta_pitch;
  cmd_host->gimbal_delta.rol = 0.0f;
  /*
   * 前馈不取反：SP yaw_vel/pitch_vel与C板绝对角、陀螺仪反馈坐标一致。
   * Gimbal_Control只对增量命令取反，不会对omega_ff取反。
   */
  cmd_host->gimbal_omega_ff.yaw = ai->filtered_yaw_vel;
  cmd_host->gimbal_omega_ff.pit = ai->filtered_pitch_vel;
  cmd_host->gimbal_omega_ff.rol = 0.0f;
  {
    const bool fire_request = (ai->from_host.mode == 2u);
    const float fire_yaw_error =
        fabsf(CircleError(target_yaw, current_yaw, M_2PI));
    const float fire_pitch_error = fabsf(target_pitch - current_pitch);
    const bool fire_aligned =
        age_ms <= AI_SP_FIRE_MAX_AGE_MS &&
        fire_yaw_error <= AI_SP_FIRE_YAW_ERROR_RAD &&
        fire_pitch_error <= AI_SP_FIRE_PITCH_ERROR_RAD;

    if (fire_request && fire_aligned) {
      if (ai->fire_stable_count < AI_SP_FIRE_STABLE_CYCLES)
        ++ai->fire_stable_count;
    } else {
      ai->fire_stable_count = 0u;
    }
    cmd_host->fire =
        fire_request && ai->fire_stable_count >= AI_SP_FIRE_STABLE_CYCLES;
  }

  CircleAdd(&ai->commanded_yaw, delta_yaw, M_2PI);
  ai->commanded_pitch += delta_pitch;
  return true;
}
