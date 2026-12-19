/*
 * 电容模组
 */

/* Includes ----------------------------------------------------------------- */
#include "cap.h"

#include "component\capacity.h"
#include "component\limiter.h"
#include "device\can.h"
#include "device\referee.h"

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
#define CAP_CUTOFF_VOLT 12.0f

/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */
/* Private function  -------------------------------------------------------- */

/**
 * @brief 按裁判系统在线状态选择电容输入功率限制
 * @param referee 裁判系统数据
 * @return 功率限制（W）
 */
float Cap_GetPowerLimit(const Referee_ForCap_t *referee) {
  /* Reserved bytes in 0x0202 are not a power measurement. The old
     PowerLimit_CapInput() estimator therefore must not be used here.
     Bench integration: request at most the referee ceiling and derate
     using the existing buffer-energy curve. Never request boost. */
  uint32_t now=HAL_GetTick();
  float limit=0.0f;
  if(referee->ref_status==REF_STATUS_OFFLINE) {
    limit=CHASSIS_POWER_MAX_WITHOUT_REF;
  } else if(referee->ref_status==REF_STATUS_RUNNING &&
     now-referee->status_ms<=REF27_CORE_TIMEOUT_MS &&
     now-referee->power_ms<=REF27_CORE_TIMEOUT_MS &&
     isfinite(referee->chassis_power_limit) && referee->chassis_power_limit>0.0f &&
     isfinite(referee->chassis_pwr_buff)) {
    limit=PowerLimit_TargetPower(referee->chassis_power_limit,referee->chassis_pwr_buff);
    if(limit>referee->chassis_power_limit) limit=referee->chassis_power_limit;
    /* Existing CAN power request is uint16 with 0.01 W resolution. */
    if(limit>655.0f) limit=655.0f;
  }
  return (isfinite(limit) && limit>0.0f)?limit:0.0f;
}

void Cap_Control(CAN_Capacitor_t *cap, const Referee_ForCap_t *referee,
                 CAN_CapOutput_t *cap_out) {
  cap_out->power_limit=Cap_GetPowerLimit(referee);
  /* 更新电容状态和百分比 */
  cap->cap_status = CAN_CAP_STATUS_RUNNING;
  cap->percentage = Capacity_GetCapacitorRemain(cap->cap_feedback.cap_volt,
                                                cap->cap_feedback.input_volt,
                                                CAP_CUTOFF_VOLT);
}

/**
 * @brief 导出电容数据
 *
 * @param cap 电容数据
 * @param ui 结构体
 */
void Cap_DumpUI(const CAN_Capacitor_t *cap, Referee_CapUI_t *ui) {
  ui->percentage = cap->percentage;
  ui->status = cap->cap_status;
}
