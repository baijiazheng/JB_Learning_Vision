/* Read-only RMUL 2027 operator status panel. No control outputs.
 * The coordinates use the protocol's fixed 1920 x 1080 canvas.
 * State advances only after the transport accepts a complete frame.
 */
#ifndef REFEREE_DASHBOARD_2027_H
#define REFEREE_DASHBOARD_2027_H
#include "referee_ui_2027.h"
#include <stdio.h>
#include <math.h>

#define REF27_DASH_LAYER 7u
#define REF27_DASH_ROWS 20u
#define REF27_DASH_ITEMS (REF27_DASH_ROWS+1u) /* text + two direction/cap graphics */
#define REF27_DASH_PERIOD_MS 250u
#define REF27_DASH_REBUILD_MS 10000u
#define REF27_DASH_TX_MS 40u
#define REF27_DASH_SLOW_TIMEOUT_MS 2500u
#define REF27_DASH_LOCAL_TIMEOUT_MS 1000u
#define REF27_DASH_YELLOW 1u
#define REF27_DASH_GREEN 2u
#define REF27_DASH_WHITE 8u

typedef struct {
  uint8_t active, robot, phase, index, adding;
  uint32_t epoch, last_cycle_ms, last_rebuild_ms;
} Ref27_DashSchedule_t;
typedef struct { uint8_t kind, index, op; } Ref27_DashAction_t;
/* kind: 1 delete layer, 2 row or graphics. */
static inline void Ref27_DashReset(Ref27_DashSchedule_t *s) { memset(s,0,sizeof(*s)); }
static inline int Ref27_DashNext(Ref27_DashSchedule_t *s,uint8_t robot,uint32_t epoch,
    uint32_t now,Ref27_DashAction_t *a) {
  if (!s->active || s->robot!=robot || s->epoch!=epoch) {
    Ref27_DashReset(s); s->active=1; s->robot=robot; s->epoch=epoch;
    s->phase=1; s->adding=1; /* clear the legacy layers 0..7 once */
  }
  if (s->phase==0) {
    if ((uint32_t)(now-s->last_rebuild_ms)>=REF27_DASH_REBUILD_MS) {
      s->phase=1; s->index=REF27_DASH_LAYER; s->adding=1;
    } else if ((uint32_t)(now-s->last_cycle_ms)>=REF27_DASH_PERIOD_MS) {
      s->phase=2; s->index=0; s->adding=0;
    } else return 0;
  }
  a->kind=s->phase; a->index=s->index; a->op=s->adding?1u:2u;
  return 1;
}
static inline void Ref27_DashCommit(Ref27_DashSchedule_t *s,uint32_t now) {
  if (s->phase==1) {
    if (s->index==REF27_DASH_LAYER) {s->phase=2; s->index=0;}
    else ++s->index;
  } else if (s->phase==2) {
    if (++s->index==REF27_DASH_ITEMS) {
      s->phase=0; s->index=0; s->last_cycle_ms=now;
      if(s->adding) s->last_rebuild_ms=now;
    }
  }
}
typedef struct {
  const char *chassis, *gimbal, *input;
  float cap_percentage, angle;
  uint8_t cap_valid, angle_valid;
} Ref27_DashLocal_t;
typedef struct {
  char text[31]; /* up to 30 ASCII bytes; no overflow, no dynamic allocation */
  uint8_t name[3], color;
  uint16_t x,y;
} Ref27_DashRow_t;
static inline int Ref27_DashDecimal(float v,unsigned *whole,unsigned *frac) {
  uint32_t scaled;
  /* Display representability only; not a physical or competition limit. */
  if(!isfinite(v) || v<0.0f || v>999.9f) return 0;
  scaled=(uint32_t)(v*10.0f+0.5f);
  *whole=(unsigned)(scaled/10u); *frac=(unsigned)(scaled%10u); return 1;
}
static inline int Ref27_DashLastEvent(const Referee_Data2027_t *d) {
  return d->meta[REF27_SHOOT].seen && d->shoot_data.bullet_type==1u && d->shoot_data.shooter_id==1u;
}
static inline int Ref27_DashLastMeasure(const Referee_Data2027_t *d,unsigned *w,unsigned *f) {
  return Ref27_DashLastEvent(d) && Ref27_DashDecimal(d->shoot_data.bullet_speed,w,f);
}
static inline void Ref27_DashFormat(Ref27_DashRow_t *r,unsigned row,
    const Referee_Data2027_t *d,const Ref27_DashLocal_t *local,uint32_t now) {
  int status=Ref27_Fresh(d,REF27_STATUS,now,REF27_CORE_TIMEOUT_MS);
  int power=Ref27_Fresh(d,REF27_POWER,now,REF27_CORE_TIMEOUT_MS);
  int core=status&&power;
  unsigned w=0,f=0,age;
  memset(r,0,sizeof(*r));
  r->name[0]='R'; r->name[1]='2'; r->name[2]=(uint8_t)('A'+row);
  r->color=REF27_DASH_WHITE;
  r->x=(uint16_t)(row<10u?48u:1370u);
  r->y=(uint16_t)(970u-45u*(row<10u?row:row-10u));
#define FMT(...) ((void)snprintf(r->text,sizeof(r->text),__VA_ARGS__))
#define MISSING(...) do {r->color=REF27_DASH_YELLOW; FMT(__VA_ARGS__);} while(0)
  switch(row) {
    case 0:
      if(status) FMT("RM27  ID:%u LV:%u",(unsigned)d->robot_status.robot_id,(unsigned)d->robot_status.robot_level);
      else MISSING("RM27  ID:-- LV:--");
      break;
    case 1:
      if(status) FMT("HP: %u/%u",(unsigned)d->robot_status.remain_hp,(unsigned)d->robot_status.max_hp);
      else MISSING("HP: --/--");
      break;
    case 2:
      if(Ref27_Fresh(d,REF27_GAME,now,REF27_DASH_SLOW_TIMEOUT_MS)) {
        static const char *const phases[]={"WAIT","PREP","CHECK","COUNT","RUN","END"};
        unsigned phase=d->game_status.game_progress;
        FMT("%s %s %us",d->game_status.game_type==5u?"1V1":"GAME",phase<6u?phases[phase]:"?",(unsigned)d->game_status.stage_remain_time);
      } else MISSING("GAME: --");
      break;
    case 3:
      if(status) FMT("PWR LIMIT: %u W",(unsigned)d->robot_status.chassis_power_limit);
      else MISSING("PWR LIMIT: -- W");
      break;
    case 4:
      if(power) FMT("BUFFER: %u J",(unsigned)d->power_heat.chassis_pwr_buff);
      else MISSING("BUFFER: -- J");
      break;
    case 5:
      if(core) {r->color=REF27_DASH_GREEN; FMT("REF: OK  CH PWR:%s",(d->robot_status.power_output&2u)?"ON":"OFF");}
      else MISSING("REF: CORE STALE");
      break;
    case 6:
      if(local->cap_valid && isfinite(local->cap_percentage) && local->cap_percentage>=0.0f && local->cap_percentage<=1.0f)
        FMT("CAP: %u%%",(unsigned)(local->cap_percentage*100.0f+0.5f));
      else MISSING("CAP: --");
      break;
    case 7:
      if(Ref27_Fresh(d,REF27_WARNING,now,REF27_DASH_SLOW_TIMEOUT_MS))
        FMT("WARN: L%u ID%u N%u",(unsigned)d->warning.level,(unsigned)d->warning.offending_robot_id,(unsigned)d->warning.count);
      else MISSING("WARN: --");
      break;
    case 8:
      if(Ref27_Fresh(d,REF27_HP,now,REF27_DASH_SLOW_TIMEOUT_MS))
        FMT("CONTROL: %u/%u",(unsigned)d->game_robot_hp.ally_control_degree,(unsigned)d->game_robot_hp.enemy_control_degree);
      else MISSING("CONTROL: --/--");
      break;
    case 9:
      if(Ref27_Fresh(d,REF27_RFID,now,REF27_DASH_SLOW_TIMEOUT_MS))
        FMT("RFID: %08lX/%04X",(unsigned long)d->rfid.rfid_status,(unsigned)d->rfid.rfid_status_2);
      else MISSING("RFID: --");
      break;
    case 10: if(local->chassis) FMT("CHAS: %s",local->chassis); else MISSING("CHAS: --"); break;
    case 11: if(local->gimbal) FMT("GMBL: %s",local->gimbal); else MISSING("GMBL: --"); break;
    case 12: if(local->input) FMT("CTRL: %s",local->input); else MISSING("CTRL: --"); break;
    case 13: MISSING("SHOOT: BENCH LOCK"); break;
    case 14:
      if(Ref27_DashLastMeasure(d,&w,&f)) FMT("LAST SPD: %u.%u m/s",w,f);
      else MISSING("LAST SPD: -- m/s");
      break;
    case 15:
      if(Ref27_DashLastEvent(d)) {
        age=(unsigned)((uint32_t)(now-d->meta[REF27_SHOOT].last_ms)/1000u);
        if(age>999u) FMT("LAST FREQ: %uHz >999s",(unsigned)d->shoot_data.bullet_freq);
        else FMT("LAST FREQ: %uHz %us",(unsigned)d->shoot_data.bullet_freq,age);
      } else MISSING("LAST FREQ: -- Hz");
      break;
    case 16:
      if(Ref27_Fresh(d,REF27_ALLOWANCE,now,REF27_CORE_TIMEOUT_MS))
        FMT("ALLOW: %u",(unsigned)d->bullet_remain.bullet_17_remain);
      else MISSING("ALLOW: --");
      break;
    case 17:
      if(status && Ref27_DashDecimal(d->robot_status.bullet_speed_limit,&w,&f)) FMT("SPD LIMIT: %u.%u m/s",w,f);
      else MISSING("SPD LIMIT: -- m/s");
      break;
    case 18:
      if(core) FMT("HEAT: %u/%u",(unsigned)d->power_heat.shoot_id1_17_heat,(unsigned)d->robot_status.shooter_heat_limit);
      else MISSING("HEAT: --/--");
      break;
    case 19:
      if(status) FMT("COOL: %u/s",(unsigned)d->robot_status.shooter_cooling_value);
      else MISSING("COOL: --/s");
      break;
    default: MISSING("--"); break;
  }
#undef FMT
#undef MISSING
}
/* Reuse the official 0x0110 string figure layout. The final 30 bytes are text. */
static inline void Ref27_DashEncodeRow(uint8_t *p,const Ref27_DashRow_t *r,unsigned op) {
  size_t n=0;
  while(n<30u && r->text[n]) ++n;
  Ref27_EncodeFigure(p,r->name,op,7,REF27_DASH_LAYER,r->color,18,(unsigned)n,2,r->x,r->y,0,0,0);
  memset(p+15,0,30); memcpy(p+15,r->text,n);
}
#endif
