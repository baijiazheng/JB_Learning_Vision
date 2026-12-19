/*
  裁判系统抽象。
*/

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------------- */
#include <cmsis_os2.h>
#include <stdbool.h>

#include "component\cmd.h"
#include "component\ui.h"
#include "component\user_math.h"
#include "device\can.h"
#include "device\device.h"

/* Exported constants ------------------------------------------------------- */
/* Exported macro ----------------------------------------------------------- */
#define REF_SWITCH_STATUS(ref, stat) ((ref).ref_status = (stat))
#define CHASSIS_POWER_MAX_WITHOUT_REF 170.0f /* 原工程离线底盘功率限制 */

#define REF_UI_MAX_GRAPIC_NUM (7)
#define REF_UI_MAX_STRING_NUM (7)
#define REF_UI_MAX_DEL_NUM (3)

/* Exported types ----------------------------------------------------------- */
typedef struct __packed {
  uint8_t sof;
  uint16_t data_length;
  uint8_t seq;
  uint8_t crc8;
} Referee_Header_t;

typedef enum { REF_STATUS_OFFLINE = 0, REF_STATUS_RUNNING } Referee_Status_t;

#include "referee_protocol_2027.h"
#include "referee_stream.h"
#include "referee_dashboard_2027.h"

typedef uint16_t Referee_Tail_t;

typedef enum {
  REF_BOT_RED_HERO = 1,
  REF_BOT_RED_RESERVED = 2,
  REF_BOT_RED_INFANTRY_1 = 3,
  REF_BOT_RED_INFANTRY_2 = 4,
  REF_BOT_RED_INFANTRY_3 = 5,
  REF_BOT_RED_DRONE = 6,
  REF_BOT_RED_SENTRY = 7,
  REF_BOT_RED_RADER = 9,
  REF_BOT_BLU_HERO = 101,
  REF_BOT_BLU_RESERVED = 102,
  REF_BOT_BLU_INFANTRY_1 = 103,
  REF_BOT_BLU_INFANTRY_2 = 104,
  REF_BOT_BLU_INFANTRY_3 = 105,
  REF_BOT_BLU_DRONE = 106,
  REF_BOT_BLU_SENTRY = 107,
  REF_BOT_BLU_RADER = 109,
} Referee_RobotID_t;

typedef enum {
  REF_CL_RED_HERO = 0x0101,
  REF_CL_RED_RESERVED = 0x0102,
  REF_CL_RED_INFANTRY_1 = 0x0103,
  REF_CL_RED_INFANTRY_2 = 0x0104,
  REF_CL_RED_INFANTRY_3 = 0x0105,
  REF_CL_RED_DRONE = 0x0106,
  REF_CL_BLU_HERO = 0x0165,
  REF_CL_BLU_RESERVED = 0x0166,
  REF_CL_BLU_INFANTRY_1 = 0x0167,
  REF_CL_BLU_INFANTRY_2 = 0x0168,
  REF_CL_BLU_INFANTRY_3 = 0x0169,
  REF_CL_BLU_DRONE = 0x016A,
} Referee_ClientID_t;

typedef enum {
  REF_STDNT_CMD_ID_UI_DEL = 0x0100,
  REF_STDNT_CMD_ID_UI_DRAW1 = 0x0101,
  REF_STDNT_CMD_ID_UI_DRAW2 = 0x0102,
  REF_STDNT_CMD_ID_UI_DRAW5 = 0x0103,
  REF_STDNT_CMD_ID_UI_DRAW7 = 0x0104,
  REF_STDNT_CMD_ID_UI_STR = 0x0110,

  REF_STDNT_CMD_ID_CUSTOM = 0x0200,
} Referee_StudentCMDID_t;

typedef struct {
  Referee_Status_t ref_status;
  Referee_Data2027_t data;
  RefStream_t stream;
  uint32_t rx_errors, rx_overruns, rx_restarts, tx_ok, tx_fail;
  uint32_t last_rx_ms;
  uint16_t last_cmd, last_length;
} Referee_t;

typedef struct {
  CMD_ChassisMode_t mode;
  float angle;
} Referee_ChassisUI_t;

typedef struct {
  float percentage;
  CAN_CapStatus_t status;
} Referee_CapUI_t;

typedef struct {
  CMD_GimbalMode_t mode;
} Referee_GimbalUI_t;

typedef struct {
  CMD_ShootMode_t mode;
  CMD_FireMode_t fire;
} Referee_ShootUI_t;

typedef struct {
  /* UI缓冲数据 */
  UI_Ele_t grapic[REF_UI_MAX_GRAPIC_NUM];
  UI_Drawcharacter_t character_data[REF_UI_MAX_STRING_NUM];
  UI_Del_t del[REF_UI_MAX_DEL_NUM];
  /* 待发送数量 */
  uint8_t grapic_counter;
  uint8_t character_counter;
  uint8_t del_counter;
  /* UI所需信息 */
  Referee_CapUI_t cap_ui;
  Referee_ChassisUI_t chassis_ui;
  Referee_ShootUI_t shoot_ui;
  Referee_GimbalUI_t gimbal_ui;
  bool cmd_pc;
  /* Read-only dashboard scheduler and local sample freshness. */
  Ref27_DashSchedule_t dashboard;
  uint32_t cap_ms, chassis_ms, gimbal_ms, cmd_ms;
  uint8_t cap_seen, chassis_seen, gimbal_seen, cmd_seen;
  /* 屏幕分辨率 */
  const CMD_Screen_t *screen;
} Referee_UI_t;

typedef struct __packed {
  uint16_t data_cmd_id;
  uint16_t sender_ID;
  uint16_t receiver_ID;
} Referee_Interactive_Header_t;

typedef struct __packed {
  Referee_Header_t header;
  uint16_t cmd_id;
  Referee_Interactive_Header_t IA_header;
  UI_Drawgrapic_1_t data;
  uint16_t crc16;
} Referee_UI_Drawgrapic_1_t;

typedef struct __packed {
  Referee_Header_t header;
  uint16_t cmd_id;
  Referee_Interactive_Header_t IA_header;
  UI_Drawgrapic_2_t data;
  uint16_t crc16;
} Referee_UI_Drawgrapic_2_t;

typedef struct __packed {
  Referee_Header_t header;
  uint16_t cmd_id;
  Referee_Interactive_Header_t IA_header;
  UI_Drawgrapic_5_t data;
  uint16_t crc16;
} Referee_UI_Drawgrapic_5_t;

typedef struct __packed {
  Referee_Header_t header;
  uint16_t cmd_id;
  Referee_Interactive_Header_t IA_header;
  UI_Drawgrapic_7_t data;
  uint16_t crc16;
} Referee_UI_Drawgrapic_7_t;

typedef struct __packed {
  Referee_Header_t header;
  uint16_t cmd_id;
  Referee_Interactive_Header_t IA_header;
  UI_Drawcharacter_t data;
  uint16_t crc16;
} Referee_UI_Drawcharacter_t;

typedef struct __packed {
  Referee_Header_t header;
  uint16_t cmd_id;
  Referee_Interactive_Header_t IA_header;
  UI_Del_t data;
  uint16_t crc16;
} Referee_UI_Del_t;

typedef struct {
  Referee_Status_t ref_status;
  float chassis_power_limit;
  float chassis_pwr_buff;
  uint32_t status_ms, power_ms;
} Referee_ForCap_t;

typedef struct {
  Referee_Status_t ref_status;
  float bullet_speed;       /* 裁判系统弹速：优先最近一次实测，其次规则弹速上限 */
  uint32_t bullet_speed_ms; /* 数据对应的裁判系统本地接收时刻 */
  bool bullet_speed_valid;
} Referee_ForAI_t;

typedef struct {
  Referee_Status_t ref_status;
  float chassis_power_limit;
  float chassis_pwr_buff;
  uint32_t status_ms, power_ms;
  bool chassis_enabled;
} Referee_ForChassis_t;

typedef struct {
  Referee_Status_t ref_status;
  Referee_PowerHeat_t power_heat;
  Referee_RobotStatus_t robot_status;
  Referee_ShootData_t shoot_data;
  Referee_BulletRemain_t allowance;
  uint32_t status_ms, power_ms, shoot_ms, allowance_ms;
  bool status_valid, power_valid, shoot_seen, allowance_valid;
} Referee_ForShoot_t;

/* Exported functions prototypes -------------------------------------------- */
int8_t Referee_Init(Referee_t *ref, Referee_UI_t *ui,
                    const CMD_Screen_t *screen);
int8_t Referee_Restart(void);

int8_t Referee_StartReceiving(Referee_t *ref);
int8_t Referee_Parse(Referee_t *ref);
void Referee_HandleOffline(Referee_t *referee);
int8_t Referee_SetHeader(Referee_Interactive_Header_t *header,
                         Referee_StudentCMDID_t cmd_id, uint8_t sender_id);
int8_t Referee_StartSend(uint8_t *data, uint32_t len);
int8_t Referee_MoveData(void *data, void *tmp, uint32_t len);
int8_t Referee_PackUI(Referee_UI_t *ui, Referee_t *ref);
UI_Ele_t *Referee_GetGrapicAdd(Referee_UI_t *ref_ui);
UI_Drawcharacter_t *Referee_GetCharacterAdd(Referee_UI_t *ref_ui);
uint8_t Referee_PraseCmd(Referee_UI_t *ref_ui, CMD_UI_t cmd);
uint8_t Referee_PackCap(Referee_ForCap_t *cap, const Referee_t *ref);
uint8_t Referee_PackShoot(Referee_ForShoot_t *ai, Referee_t *ref);
uint8_t Referee_PackChassis(Referee_ForChassis_t *chassis,
                            const Referee_t *ref);
uint8_t Referee_PackAI(Referee_ForAI_t *shoot, const Referee_t *ref);
uint8_t Referee_UIRefresh(Referee_UI_t *ui, Referee_t *ref);
#ifdef __cplusplus
}
#endif
