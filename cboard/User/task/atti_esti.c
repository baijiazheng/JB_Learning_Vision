/*
  姿态解算任务。

  控制IMU加热到指定温度防止温漂，收集IMU数据给AHRS算法。

  收集BMI088的数据，解算后得到四元数，转换为欧拉角之后放到消息队列中，
  等待其他任务取用。
*/

/* Includes ----------------------------------------------------------------- */
#include <string.h>

#include "bsp\mm.h"
#include "bsp\pwm.h"
#include "bsp\usb.h"
#include "component\ahrs.h"
#include "component\pid.h"
#include "device\bmi088.h"
#include "device/ai_pose_telemetry.h"
#include "device\ist8310.h"
#include "task\user_task.h"

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
/* For hand-eye calibration, default to stable 6-axis fusion. Enable only
 * after IST8310 calibration and axis alignment are verified. */
#define ATTI_USE_MAGNETOMETER (0)
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */

#ifdef DEBUG
BMI088_t bmi088;
IST8310_t ist8310;

AHRS_t gimbal_ahrs;
AHRS_Eulr_t eulr_to_send;

KPID_t imu_temp_ctrl_pid;
#else
static BMI088_t bmi088;
static IST8310_t ist8310;

static AHRS_t gimbal_ahrs;
static AHRS_Eulr_t eulr_to_send;

static KPID_t imu_temp_ctrl_pid;
#endif

static AI_PoseSample_t ai_pose_sample; /* only written by this task */

static const KPID_Params_t imu_temp_ctrl_pid_param = {
    .k = 0.15f,
    .p = 1.0f,
    .i = 0.0f,
    .d = 0.0f,
    .i_limit = 1.0f,
    .out_limit = 1.0f,
};

/* Private function  -------------------------------------------------------- */
/* Exported functions ------------------------------------------------------- */

/**
 * \brief 姿态解算
 *
 * \param argument 未使用
 */
void Task_AttiEsti(void *argument) {
  (void)argument; /* 未使用argument，消除警告 */

  /* 初始化设备 */
  BMI088_Init(&bmi088, &(task_runtime.cfg.cali.bmi088));
#if ATTI_USE_MAGNETOMETER
  IST8310_Init(&ist8310, &(task_runtime.cfg.cali.ist8310));
  IST8310_WaitNew(osWaitForever);
  IST8310_StartDmaRecv();
  IST8310_WaitDmaCplt();
  IST8310_Parse(&ist8310);
  AHRS_Init(&gimbal_ahrs, &ist8310.magn, BMI088_GetUpdateFreq(&bmi088));
#else
  AHRS_Init(&gimbal_ahrs, NULL, BMI088_GetUpdateFreq(&bmi088));
#endif

  /* 初始化IMU温度控制PID，防止温漂 */
  PID_Init(&imu_temp_ctrl_pid, KPID_MODE_NO_D,
           1.0f / BMI088_GetUpdateFreq(&bmi088), &imu_temp_ctrl_pid_param);

  /* IMU温度控制PWM输出 */
  BSP_PWM_Start(BSP_PWM_IMU_HEAT);

  while (1) {
#ifdef DEBUG
    /* 记录任务所使用的的栈空间 */
    task_runtime.stack_water_mark.atti_esti =
        osThreadGetStackSpace(osThreadGetId());
#endif
    /* 等待IMU新数据 */
    BMI088_WaitNew();

    /* 开始数据接收DMA，加速度计和陀螺仪共用同一个SPI接口，
     * 一次只能开启一个DMA
     */
    BMI088_AcclStartDmaRecv();
    BMI088_AcclWaitDmaCplt();

    BMI088_GyroStartDmaRecv();
    BMI088_GyroWaitDmaCplt();

#if ATTI_USE_MAGNETOMETER
    bool magn_updated = false;
    if (IST8310_WaitNew(0)) {
      IST8310_StartDmaRecv();
      IST8310_WaitDmaCplt();
      magn_updated = true;
    }
#endif

    /* 锁住RTOS内核防止数据解析过程中断，造成错误 */
    osKernelLock();
    BMI088_ParseAccl(&bmi088);
    BMI088_ParseGyro(&bmi088);
#if ATTI_USE_MAGNETOMETER
    if (magn_updated) IST8310_Parse(&ist8310);
    AHRS_Update(&gimbal_ahrs, &bmi088.accl, &bmi088.gyro, &ist8310.magn);
#else
    AHRS_Update(&gimbal_ahrs, &bmi088.accl, &bmi088.gyro, NULL);
#endif

    /* 根据解析出来的四元数计算欧拉角 */
    AHRS_GetEulr(&eulr_to_send, &gimbal_ahrs);
    /* 同一采样周期的姿态、角速度，避免抢占原云台反馈队列。 */
    ++ai_pose_sample.sample_seq;
    ai_pose_sample.sample_ms = osKernelGetTickCount(); /* 1 kHz RTOS tick */
    ai_pose_sample.quat = gimbal_ahrs.quat;
    ai_pose_sample.eulr = eulr_to_send;
    ai_pose_sample.gyro = bmi088.gyro;
    osKernelUnlock();

    /* 将需要与其他任务分享的数据放到消息队列中 */
    osMessageQueueReset(task_runtime.msgq.gimbal.accl);
    osMessageQueuePut(task_runtime.msgq.gimbal.accl, &bmi088.accl, 0, 0);
    osMessageQueueReset(task_runtime.msgq.gimbal.eulr_imu);
    osMessageQueuePut(task_runtime.msgq.gimbal.eulr_imu, &eulr_to_send, 0, 0);
    if (task_runtime.msgq.ai.pose != NULL) {
      osMessageQueueReset(task_runtime.msgq.ai.pose);
      osMessageQueuePut(task_runtime.msgq.ai.pose, &ai_pose_sample, 0, 0);
    }
    osMessageQueueReset(task_runtime.msgq.gimbal.gyro);
    osMessageQueuePut(task_runtime.msgq.gimbal.gyro, &bmi088.gyro, 0, 0);

    /* PID控制IMU温度，PWM输出 */
    BSP_PWM_Set(BSP_PWM_IMU_HEAT,
                PID_Calc(&imu_temp_ctrl_pid, 40.0f, bmi088.temp, 0.0f, 0.0f));
  }
}
