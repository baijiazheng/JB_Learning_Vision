/* RM2027 V1.0.0 (2026-10-29), common serial link. Wire layout only.
 * STM32F407 and the supported host tests are little endian, IEEE754 float32.
 * Reserved fields are bytes, never measurements. Map/interaction data are
 * captured for inspection only; no control actions are dispatched from them.
 */
#ifndef REFEREE_PROTOCOL_2027_H
#define REFEREE_PROTOCOL_2027_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#if defined(__CC_ARM)
#define REF27_PACKED __packed
#else
#define REF27_PACKED __attribute__((packed))
#endif
#define REF27_CORE_TIMEOUT_MS 500u /* local policy, not an official rule */
#define REF27_LINK_TIMEOUT_MS 1500u
#define REF27_MAX_INTERACTION 118u
#define REF27_MAX_COMMON_FRAME 127u

typedef enum {
  REF_CMD_ID_GAME_STATUS = 0x0001,
  REF_CMD_ID_GAME_RESULT = 0x0002,
  REF_CMD_ID_GAME_ROBOT_HP = 0x0003,
  REF_CMD_ID_FIELD_EVENTS = 0x0101,
  REF_CMD_ID_WARNING = 0x0104,
  REF_CMD_ID_DART_COUNTDOWN = 0x0105,
  REF_CMD_ID_ROBOT_STATUS = 0x0201,
  REF_CMD_ID_POWER_HEAT_DATA = 0x0202,
  REF_CMD_ID_ROBOT_POS = 0x0203,
  REF_CMD_ID_ROBOT_BUFF = 0x0204,
  REF_CMD_ID_ROBOT_DMG = 0x0206,
  REF_CMD_ID_SHOOT_DATA = 0x0207,
  REF_CMD_ID_BULLET_REMAINING = 0x0208,
  REF_CMD_ID_RFID = 0x0209,
  REF_CMD_ID_DART_CLIENT = 0x020A,
  REF_CMD_ID_GROUND_POSITION = 0x020B,
  REF_CMD_ID_RADAR_MARK = 0x020C,
  REF_CMD_ID_SENTRY_INFO = 0x020D,
  REF_CMD_ID_RADAR_INFO = 0x020E,
  REF_CMD_ID_INTER_STUDENT = 0x0301,
  REF_CMD_ID_CLIENT_MAP = 0x0303,
  REF_CMD_ID_RADAR_MAP = 0x0305,
  REF_CMD_ID_PATH_MAP = 0x0307,
  REF_CMD_ID_CUSTOM_INFO = 0x0308,
  REF_CMD_ID_CUSTOM_TX = 0x0310,
  REF_CMD_ID_CUSTOM_RX = 0x0311
} Referee_CMDID_t;

typedef struct REF27_PACKED {
  uint8_t game_type : 4;
  uint8_t game_progress : 4;
  uint16_t stage_remain_time;
  uint64_t sync_time_stamp;
} Referee_GameStatus_t;
typedef struct REF27_PACKED { uint8_t winner; } Referee_GameResult_t;
typedef struct REF27_PACKED {
  uint16_t ally_1_robot_HP, reserved, ally_3_robot_HP, ally_4_robot_HP;
  int16_t damage_difference;
  uint16_t ally_7_robot_HP, outpost_R_HP, ally_base_HP, outpost_B_HP;
  uint16_t enemy_base_HP, ally_control_degree, enemy_control_degree;
} Referee_GameRobotHP_t;
typedef struct REF27_PACKED { uint32_t event_data, event_data_2; } Referee_FieldEvents_t;
typedef struct REF27_PACKED { uint8_t level, offending_robot_id, count; } Referee_Warning_t;
typedef struct REF27_PACKED { uint8_t dart_remaining_time; uint16_t dart_info; } Referee_DartCountdown_t;
typedef struct REF27_PACKED {
  uint8_t robot_id, robot_level;
  /* Legacy member names retained for existing telemetry consumers. */
  uint16_t remain_hp, max_hp, shooter_cooling_value, shooter_heat_limit;
  uint16_t chassis_power_limit;
  float bullet_speed_limit;
  uint8_t power_output; /* bit0 gimbal, bit1 chassis, bit2 shooter */
} Referee_RobotStatus_t;
typedef struct REF27_PACKED {
  uint8_t reserved[8];
  uint16_t chassis_pwr_buff; /* J */
  uint16_t shoot_id1_17_heat, shoot_42_heat;
} Referee_PowerHeat_t;
typedef struct REF27_PACKED { float x, y, yaw; } Referee_RobotPos_t;
typedef struct REF27_PACKED {
  uint8_t healing_buff;
  uint16_t cooling_acc;
  uint8_t defense_buff, vulnerability_buff;
  uint16_t attack_buff;
} Referee_RobotBuff_t;
typedef struct REF27_PACKED {
  uint8_t armor_id : 4;
  uint8_t damage_type : 4;
  uint16_t hit_sequence;
  int16_t hit_position_x, hit_position_y;
} Referee_RobotDamage_t;
typedef struct REF27_PACKED {
  uint8_t bullet_type, shooter_id, bullet_freq;
  float bullet_speed;
} Referee_ShootData_t;
typedef struct REF27_PACKED {
  uint16_t bullet_17_remain, bullet_42_remain, coin_remain, fortress_allowance;
} Referee_BulletRemain_t;
typedef struct REF27_PACKED { uint32_t rfid_status; uint16_t rfid_status_2; } Referee_RFID_t;
typedef struct REF27_PACKED {
  uint8_t opening, reserved;
  uint16_t target_change_time, latest_launch_cmd_time;
} Referee_DartClient_t;
typedef struct REF27_PACKED {
  float position_x, position_y;
  uint8_t commd_keyboard, robot_id;
  uint16_t cmd_source;
} Referee_ClientMap_t;

/* Compile-time checks also work on ARM Compiler 5 without C11. */
#define REF27_SIZE(t,n) typedef char ref27_size_##t[(sizeof(t)==(n))?1:-1]
REF27_SIZE(Referee_GameStatus_t,11);
REF27_SIZE(Referee_GameResult_t,1);
REF27_SIZE(Referee_GameRobotHP_t,24);
REF27_SIZE(Referee_FieldEvents_t,8);
REF27_SIZE(Referee_Warning_t,3);
REF27_SIZE(Referee_DartCountdown_t,3);
REF27_SIZE(Referee_RobotStatus_t,17);
REF27_SIZE(Referee_PowerHeat_t,14);
REF27_SIZE(Referee_RobotPos_t,12);
REF27_SIZE(Referee_RobotBuff_t,7);
REF27_SIZE(Referee_RobotDamage_t,7);
REF27_SIZE(Referee_ShootData_t,7);
REF27_SIZE(Referee_BulletRemain_t,8);
REF27_SIZE(Referee_RFID_t,6);
REF27_SIZE(Referee_DartClient_t,6);
REF27_SIZE(Referee_ClientMap_t,12);
#undef REF27_SIZE

typedef enum {
  REF27_GAME, REF27_RESULT, REF27_HP, REF27_EVENTS, REF27_WARNING,
  REF27_DART_COUNT, REF27_STATUS, REF27_POWER, REF27_POS, REF27_BUFF,
  REF27_DAMAGE, REF27_SHOOT, REF27_ALLOWANCE, REF27_RFID, REF27_DART_CLIENT,
  REF27_MAP, REF27_INTERACTION, REF27_GROUND, REF27_RADAR_MARK,
  REF27_SENTRY, REF27_RADAR, REF27_COUNT
} Ref27_Slot_t;
typedef struct {
  uint32_t last_ms;
  uint32_t count;
  uint8_t seen;
} Ref27_PacketMeta_t;
typedef struct {
  Referee_GameStatus_t game_status;
  Referee_GameResult_t game_result;
  Referee_GameRobotHP_t game_robot_hp;
  Referee_FieldEvents_t field_event;
  Referee_Warning_t warning;
  Referee_DartCountdown_t dart_countdown;
  Referee_RobotStatus_t robot_status;
  Referee_PowerHeat_t power_heat;
  Referee_RobotPos_t robot_pos;
  Referee_RobotBuff_t robot_buff;
  Referee_RobotDamage_t robot_damage;
  Referee_ShootData_t shoot_data;
  Referee_BulletRemain_t bullet_remain;
  Referee_RFID_t rfid;
  Referee_DartClient_t dart_client;
  Referee_ClientMap_t client_map;
  uint8_t interaction[REF27_MAX_INTERACTION];
  uint16_t interaction_len;
  /* Other roles: raw inspection only, no control behavior. */
  uint8_t ground_position[40], radar_mark[2], sentry_info[14], radar_info[8];
  Ref27_PacketMeta_t meta[REF27_COUNT];
  uint32_t good_packets, bad_length, unknown_cmd, invalid_id;
  uint32_t session_epoch; /* changes when identity/freshness is invalidated */
  uint32_t last_good_ms;
  uint8_t any_seen;
} Referee_Data2027_t;

static inline int Ref27_Fresh(const Referee_Data2027_t *d, Ref27_Slot_t slot,
                             uint32_t now, uint32_t timeout) {
  return d->meta[slot].seen && (uint32_t)(now-d->meta[slot].last_ms)<=timeout;
}
static inline int Ref27_LinkFresh(const Referee_Data2027_t *d, uint32_t now) {
  return d->any_seen && (uint32_t)(now-d->last_good_ms)<=REF27_LINK_TIMEOUT_MS;
}
static inline int Ref27_CoreFresh(const Referee_Data2027_t *d, uint32_t now) {
  return Ref27_Fresh(d,REF27_STATUS,now,REF27_CORE_TIMEOUT_MS) &&
         Ref27_Fresh(d,REF27_POWER,now,REF27_CORE_TIMEOUT_MS);
}
static inline int Ref27_ValidRobotID(uint8_t id) {
  return id==1u || (id>=3u && id<=9u) || id==101u || (id>=103u && id<=109u);
}
static inline int Ref27_ClientID(uint8_t id, uint16_t *client) {
  if (id==1u || (id>=3u && id<=6u) || id==101u || (id>=103u && id<=106u)) {
    *client=(uint16_t)(0x100u+id); return 1;
  }
  return 0;
}
/* Invalidate freshness after UART loss/overrun. Preserve data for debugging. */
static inline void Ref27_Invalidate(Referee_Data2027_t *d) {
  unsigned i;
  if(d->any_seen) ++d->session_epoch;
  d->any_seen=0;
  for(i=0;i<REF27_COUNT;i++) d->meta[i].seen=0;
}
/* Call only for a CRC-validated complete frame. No unknown/old-length frame
 * can refresh the link or any packet-specific timestamp. */
static inline int Ref27_Decode(Referee_Data2027_t *d, uint16_t cmd,
                              const uint8_t *p, uint16_t n, uint32_t now) {
  Ref27_Slot_t slot;
  void *dest=0;
  size_t expected=0;
#define REF27_CASE(c,s,m) case c: slot=s; dest=&d->m; expected=sizeof(d->m); break
  if(!p) {d->bad_length++; return -1;}
  switch(cmd) {
    REF27_CASE(REF_CMD_ID_GAME_STATUS,REF27_GAME,game_status);
    REF27_CASE(REF_CMD_ID_GAME_RESULT,REF27_RESULT,game_result);
    REF27_CASE(REF_CMD_ID_GAME_ROBOT_HP,REF27_HP,game_robot_hp);
    REF27_CASE(REF_CMD_ID_FIELD_EVENTS,REF27_EVENTS,field_event);
    REF27_CASE(REF_CMD_ID_WARNING,REF27_WARNING,warning);
    REF27_CASE(REF_CMD_ID_DART_COUNTDOWN,REF27_DART_COUNT,dart_countdown);
    REF27_CASE(REF_CMD_ID_ROBOT_STATUS,REF27_STATUS,robot_status);
    REF27_CASE(REF_CMD_ID_POWER_HEAT_DATA,REF27_POWER,power_heat);
    REF27_CASE(REF_CMD_ID_ROBOT_POS,REF27_POS,robot_pos);
    REF27_CASE(REF_CMD_ID_ROBOT_BUFF,REF27_BUFF,robot_buff);
    REF27_CASE(REF_CMD_ID_ROBOT_DMG,REF27_DAMAGE,robot_damage);
    REF27_CASE(REF_CMD_ID_SHOOT_DATA,REF27_SHOOT,shoot_data);
    REF27_CASE(REF_CMD_ID_BULLET_REMAINING,REF27_ALLOWANCE,bullet_remain);
    REF27_CASE(REF_CMD_ID_RFID,REF27_RFID,rfid);
    REF27_CASE(REF_CMD_ID_DART_CLIENT,REF27_DART_CLIENT,dart_client);
    REF27_CASE(REF_CMD_ID_CLIENT_MAP,REF27_MAP,client_map);
    REF27_CASE(REF_CMD_ID_GROUND_POSITION,REF27_GROUND,ground_position);
    REF27_CASE(REF_CMD_ID_RADAR_MARK,REF27_RADAR_MARK,radar_mark);
    REF27_CASE(REF_CMD_ID_SENTRY_INFO,REF27_SENTRY,sentry_info);
    REF27_CASE(REF_CMD_ID_RADAR_INFO,REF27_RADAR,radar_info);
    case REF_CMD_ID_INTER_STUDENT:
      if(n<6u || n>REF27_MAX_INTERACTION) {d->bad_length++; return -1;}
      slot=REF27_INTERACTION; dest=d->interaction; expected=n;
      memset(d->interaction,0,sizeof(d->interaction)); d->interaction_len=n;
      break;
    default: d->unknown_cmd++; return 0;
  }
#undef REF27_CASE
  if(n!=expected || !p) {d->bad_length++; return -1;}
  if(cmd==REF_CMD_ID_ROBOT_STATUS) {
    /* Reject reserved ID; don't allow another robot's previous data to survive
     * an ID change. The new valid status is accepted below. */
    if(!Ref27_ValidRobotID(p[0])) {d->invalid_id++; Ref27_Invalidate(d); return -1;}
    if(d->meta[REF27_STATUS].count && d->robot_status.robot_id!=p[0])
      Ref27_Invalidate(d);
  }
  memcpy(dest,p,n);
  d->meta[slot].seen=1; d->meta[slot].last_ms=now; d->meta[slot].count++;
  d->last_good_ms=now; d->any_seen=1; d->good_packets++;
  return 1;
}
#endif
