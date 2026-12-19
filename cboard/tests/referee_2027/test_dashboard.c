/* Host tests of the exact dashboard scheduler, formatter and wire encoding. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "../../User/device/referee_dashboard_2027.h"

static void check_row(const Referee_Data2027_t *d, const Ref27_DashLocal_t *l,
    unsigned index,uint32_t now,const char *expected) {
  Ref27_DashRow_t r;
  Ref27_DashFormat(&r,index,d,l,now);
  if(strcmp(r.text,expected)!=0) {fprintf(stderr,"row %u got '%s' expected '%s'\n",index,r.text,expected); assert(0);}
  assert(strlen(r.text)<=30u);
}
int main(void) {
  Referee_Data2027_t d={0};
  Ref27_DashLocal_t local={0};
  Ref27_DashRow_t r;
  Ref27_DashSchedule_t s={0};
  Ref27_DashAction_t a,b;
  uint8_t buf[127],names[REF27_DASH_ROWS][3];
  uint32_t now=5000u;
  unsigned i,j;
  uint16_t client, len;
  /* Source-independent byte fixtures, RM2027 printed pp. 8,13–17. */
  const uint8_t status[17]={103,2,200,0,250,0,40,0,100,0,80,0,0,0,0xc0,0x41,7};
  const uint8_t power[14]={0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,60,0,30,0,0,0};
  const uint8_t shot[7]={1,1,8,0,0,0xc4,0x41}; /* 24.5 m/s, 8Hz */
  const uint8_t allow[8]={70,0,0,0,15,0,0,0};
  const uint8_t game[11]={0x45,120,0,0,0,0,0,0,0,0,0};
  check_row(&d,&local,1,now,"HP: --/--");
  check_row(&d,&local,4,now,"BUFFER: -- J");
  check_row(&d,&local,14,now,"LAST SPD: -- m/s");
  check_row(&d,&local,15,now,"LAST FREQ: -- Hz");
  check_row(&d,&local,16,now,"ALLOW: --");
  check_row(&d,&local,18,now,"HEAT: --/--");
  puts("PASS D01 absent data never displayed as valid zero");
  assert(Ref27_Decode(&d,0x0201,status,17,now)==1);
  assert(Ref27_Decode(&d,0x0202,power,14,now)==1);
  assert(Ref27_Decode(&d,0x0207,shot,7,now)==1);
  assert(Ref27_Decode(&d,0x0208,allow,8,now)==1);
  assert(Ref27_Decode(&d,0x0001,game,11,now)==1);
  local.cap_valid=1;local.cap_percentage=0.75f;local.chassis="FOLLOW";local.gimbal="ABS";local.input="RC";
  check_row(&d,&local,0,now,"RM27  ID:103 LV:2");
  check_row(&d,&local,1,now,"HP: 200/250");
  check_row(&d,&local,2,now,"1V1 RUN 120s");
  check_row(&d,&local,3,now,"PWR LIMIT: 80 W");
  check_row(&d,&local,4,now,"BUFFER: 60 J");
  check_row(&d,&local,5,now,"REF: OK  CH PWR:ON");
  check_row(&d,&local,6,now,"CAP: 75%");
  check_row(&d,&local,10,now,"CHAS: FOLLOW");
  check_row(&d,&local,11,now,"GMBL: ABS");
  check_row(&d,&local,12,now,"CTRL: RC");
  check_row(&d,&local,13,now,"SHOOT: BENCH LOCK");
  check_row(&d,&local,14,now,"LAST SPD: 24.5 m/s");
  check_row(&d,&local,15,now,"LAST FREQ: 8Hz 0s");
  check_row(&d,&local,16,now,"ALLOW: 70");
  check_row(&d,&local,17,now,"SPD LIMIT: 24.0 m/s");
  check_row(&d,&local,18,now,"HEAT: 30/100");
  check_row(&d,&local,19,now,"COOL: 40/s");
  puts("PASS D02 official byte fixtures through decoded status and dashboard labels");
  check_row(&d,&local,5,now+501,"REF: CORE STALE");
  check_row(&d,&local,4,now+501,"BUFFER: -- J");
  check_row(&d,&local,16,now+501,"ALLOW: --");
  check_row(&d,&local,15,now+2300,"LAST FREQ: 8Hz 2s");
  check_row(&d,&local,2,now+2501,"GAME: --");
  check_row(&d,&local,15,now+1000000,"LAST FREQ: 8Hz >999s");
  puts("PASS D03 independent packet expiry and historical event age");
  d.shoot_data.bullet_speed=NAN; check_row(&d,&local,14,now,"LAST SPD: -- m/s");
  d.shoot_data.bullet_speed=INFINITY; check_row(&d,&local,14,now,"LAST SPD: -- m/s");
  d.shoot_data.bullet_speed=-1.0f; check_row(&d,&local,14,now,"LAST SPD: -- m/s");
  d.shoot_data.bullet_speed=1000.0f; check_row(&d,&local,14,now,"LAST SPD: -- m/s");
  d.shoot_data.bullet_speed=24.5f; d.shoot_data.shooter_id=3; check_row(&d,&local,14,now,"LAST SPD: -- m/s");
  d.shoot_data.shooter_id=1; local.cap_percentage=NAN; check_row(&d,&local,6,now,"CAP: --");
  puts("PASS D04 nonfinite, negative, out-of-display-range, wrong device and invalid local values");
  /* Each row must have a unique 3-byte name and an on-canvas anchor. */
  for(i=0;i<REF27_DASH_ROWS;i++) {
    Ref27_DashFormat(&r,i,&d,&local,now); memcpy(names[i],r.name,3);
    assert(r.x<1920 && r.y<1080 && strlen(r.text)<=30u);
    for(j=0;j<i;j++) assert(memcmp(names[j],r.name,3)!=0);
    assert(Ref27_ClientID(103,&client) && client==0x167);
    memset(buf,0,sizeof(buf));Ref27_DashEncodeRow(buf+13,&r,1);
    len=Ref27_BuildInteraction(buf,0x0110,103,client,45,17);
    assert(len==60 && RefStream_U16(buf+1)==51 && RefStream_U16(buf+5)==0x301);
    assert(RefStream_U16(buf+7)==0x110 && RefStream_U16(buf+11)==0x167);
    assert(memcmp(buf+13,r.name,3)==0 && memcmp(buf+28,r.text,strlen(r.text))==0);
    assert((buf[16]&7u)==1u && ((buf[16]>>3)&7u)==7u);
    assert(RefStream_CRC16(buf,len-2)==RefStream_U16(buf+len-2));
    for(j=(unsigned)strlen(r.text);j<30;j++) assert(buf[28+j]==0);
  }
  puts("PASS D05 every row has unique identity, bounds, exact 60-byte string packet, CRC and zero padding");
  /* Initialization, retry without commit, subsequent add and rewrite cycle. */
  for(i=0;i<=REF27_DASH_LAYER;i++) {
    assert(Ref27_DashNext(&s,103,0,now,&a)&&a.kind==1&&a.index==i);
    assert(Ref27_DashNext(&s,103,0,now+10,&b)&&b.kind==a.kind&&b.index==a.index);
    Ref27_DashCommit(&s,now);now+=40;
  }
  for(i=0;i<REF27_DASH_ITEMS;i++) {
    assert(Ref27_DashNext(&s,103,0,now,&a)&&a.kind==2&&a.index==i&&a.op==1);
    assert(Ref27_DashNext(&s,103,0,now,&b)&&b.index==i);
    Ref27_DashCommit(&s,now);now+=40;
  }
  assert(!Ref27_DashNext(&s,103,0,now,&a));now+=REF27_DASH_PERIOD_MS;
  for(i=0;i<REF27_DASH_ITEMS;i++) {
    assert(Ref27_DashNext(&s,103,0,now,&a)&&a.kind==2&&a.index==i&&a.op==2);
    Ref27_DashCommit(&s,now);now+=40;
  }
  puts("PASS D06 initial cleanup, add cycle, retry without commit and modify cycle");
  now+=REF27_DASH_REBUILD_MS;
  assert(Ref27_DashNext(&s,103,0,now,&a)&&a.kind==1&&a.index==REF27_DASH_LAYER);
  Ref27_DashCommit(&s,now);
  assert(Ref27_DashNext(&s,103,0,now,&a)&&a.kind==2&&a.index==0&&a.op==1);
  assert(Ref27_DashNext(&s,3,0,now,&a)&&a.kind==1&&a.index==0);
  Ref27_DashCommit(&s,now);
  assert(Ref27_DashNext(&s,3,1,now,&a)&&a.kind==1&&a.index==0);
  Ref27_DashReset(&s);assert(Ref27_DashNext(&s,3,1,now,&a)&&a.kind==1&&a.index==0);
  puts("PASS D07 periodic redraw and new ID/session/disconnect recovery");
  s.active=1;s.robot=3;s.epoch=1;s.phase=0;s.last_rebuild_ms=UINT32_MAX-100;s.last_cycle_ms=UINT32_MAX-100;
  assert(!Ref27_DashNext(&s,3,1,20,&a));
  assert(Ref27_DashNext(&s,3,1,500,&a)&&a.kind==2&&a.op==2);
  puts("PASS D08 scheduler millisecond rollover");
  {uint32_t epoch=d.session_epoch;uint8_t invalid[17]={2};
    assert(Ref27_Decode(&d,0x0201,invalid,17,now)==-1);
    assert(d.session_epoch==epoch+1u && !d.meta[REF27_SHOOT].seen && !d.meta[REF27_POWER].seen);
    assert(d.invalid_id==1);
    check_row(&d,&local,14,now,"LAST SPD: -- m/s");
    assert(Ref27_Decode(&d,0x0301,NULL,6,now)==-1 && !d.meta[REF27_INTERACTION].seen && d.interaction_len==0);
  }
  puts("PASS D09 invalid identity clears session and null-payload interaction leaves no state");
  return 0;
}
