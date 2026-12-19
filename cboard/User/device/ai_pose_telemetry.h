/* Read-only IMU/pose telemetry for an independent Jetson receiver.
 * Not the upstream sp_vision_25 wire protocol. No actuator commands. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "component/ahrs.h"

/* Set to 0 at build time to retain the previous legacy USB TX format. */
#ifndef AI_USB_POSE_TELEMETRY
#define AI_USB_POSE_TELEMETRY 1
#endif
#define AI_POSE_VERSION 1u
#define AI_POSE_PAYLOAD_LEN 48u
#define AI_POSE_FRAME_LEN 56u
#define AI_POSE_MAX_AGE_MS 50u

typedef struct {
  uint32_t sample_seq;
  uint32_t sample_ms;
  AHRS_Quaternion_t quat; /* w,x,y,z */
  AHRS_Eulr_t eulr;       /* original AHRS axes, rad */
  AHRS_Gyro_t gyro;       /* IMU local x,y,z, rad/s */
} AI_PoseSample_t;

/* Byte offsets (little-endian), independent of C struct padding:
 * 0..3 "RMIM", 4 version, 5 payload len, 6 seq, 10 ms,
 * 14 q0..q3, 30 yaw/pit/rol, 42 gx/gy/gz, 54 CRC16. */
bool AI_PoseEncode(uint8_t frame[AI_POSE_FRAME_LEN],
                   const AI_PoseSample_t *sample);
int8_t AI_SendPose(const AI_PoseSample_t *sample);
