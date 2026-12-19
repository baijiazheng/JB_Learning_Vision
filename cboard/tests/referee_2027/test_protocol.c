#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../../User/device/referee_protocol_2027.h"
#include "../../User/device/referee_stream.h"
#include "../../User/device/referee_ui_2027.h"

/* Independent reference CRC implementation from the original project. */
uint8_t CRC8_Calc(const uint8_t *,size_t,uint8_t);
uint16_t CRC16_Calc(const uint8_t *,size_t,uint16_t);

typedef struct { Referee_Data2027_t data; uint32_t now; } Context;
static void decode(void *ctx,uint16_t id,uint8_t seq,const uint8_t *p,uint16_t len) {
  Context *c=ctx; (void)seq; Ref27_Decode(&c->data,id,p,len,c->now);
}
static size_t make_frame(uint8_t *p,uint16_t id,const uint8_t *payload,uint16_t n) {
  p[0]=0xa5; p[1]=(uint8_t)n; p[2]=(uint8_t)(n>>8); p[3]=17;
  p[4]=CRC8_Calc(p,4,0xff); p[5]=(uint8_t)id; p[6]=(uint8_t)(id>>8);
  memcpy(p+7,payload,n); uint16_t crc=CRC16_Calc(p,n+7u,0xffff);
  p[n+7u]=(uint8_t)crc; p[n+8u]=(uint8_t)(crc>>8); return n+9u;
}
/* Fixtures are literal byte arrays derived from RM2027 V1.0.0 offsets,
 * not from serializing the C structs under test. Values are synthetic. */
static const uint8_t status[17]={3,2,0x2c,1,0x90,1,40,0,80,0,60,0,0,0,0xa0,0x41,3};
static const uint8_t power[14]={0xef,0xbe,0xad,0xde,0xff,0xff,0xff,0xff,25,0,30,0,40,0};
static void check_core(const Context *c) {
  const Referee_RobotStatus_t *s=&c->data.robot_status;
  const Referee_PowerHeat_t *p=&c->data.power_heat;
  assert(s->robot_id==3 && s->robot_level==2 && s->remain_hp==300 && s->max_hp==400);
  assert(s->shooter_cooling_value==40 && s->shooter_heat_limit==80 && s->chassis_power_limit==60);
  assert(s->bullet_speed_limit==20.0f && s->power_output==3);
  assert(p->chassis_pwr_buff==25 && p->shoot_id1_17_heat==30 && p->shoot_42_heat==40);
  assert(Ref27_CoreFresh(&c->data,c->now));
}
int main(void) {
  uint8_t buf[2048],noise[1024],p[118];
  RefStream_t stream; Context c; size_t a,b,i,j;
  #define RESET() do {memset(&stream,0,sizeof(stream));memset(&c,0,sizeof(c));c.now=100;}while(0)
  #define FEED(p,n) RefStream_Feed(&stream,p,n,decode,&c)
  for(i=0;i<sizeof(noise);i++) noise[i]=(uint8_t)(i*91u+17u);
  for(i=0;i<sizeof(noise);i++) {
    assert(RefStream_CRC8(noise,i)==CRC8_Calc(noise,i,0xff));
    assert(RefStream_CRC16(noise,i)==CRC16_Calc(noise,i,0xffff));
  }
  puts("PASS 01 CRC8/CRC16 vs original tables (1024 lengths)");
  a=make_frame(buf,0x0201,status,sizeof(status)); b=make_frame(buf+a,0x0202,power,sizeof(power));
  for(i=0;i<=a+b;i++) {RESET();FEED(buf,i);FEED(buf+i,a+b-i);check_core(&c);assert(stream.valid==2 && stream.used==0);}
  puts("PASS 02 2027 0x0201/0x0202 offsets and all 50 split boundaries");
  RESET();for(i=0;i<a+b;i++) FEED(buf+i,1);check_core(&c);assert(c.data.good_packets==2);
  puts("PASS 03 byte-at-a-time and concatenated frames");
  RESET();a=make_frame(buf,0x0201,status,13);b=make_frame(buf+a,0x0202,power,14);FEED(buf,a+b);
  assert(c.data.bad_length==1 && c.data.good_packets==1 && !Ref27_CoreFresh(&c.data,c.now));
  puts("PASS 04 old 13-byte 0x0201 is rejected without losing following frame");
  RESET();memset(p,0,16);a=make_frame(buf,0x0202,p,16);b=make_frame(buf+a,0x0201,status,17);FEED(buf,a+b);
  assert(c.data.bad_length==1 && c.data.good_packets==1 && !Ref27_CoreFresh(&c.data,c.now));
  puts("PASS 05 old 16-byte 0x0202 is rejected");
  RESET();a=make_frame(buf,0x0304,p,12);b=make_frame(buf+a,0x0201,status,17);FEED(buf,a+b);
  assert(c.data.unknown_cmd==1 && c.data.good_packets==1 && c.data.robot_status.robot_id==3);
  puts("PASS 06 removed/unknown ID skips by frame length");
  RESET();a=make_frame(buf,0x0201,status,17);buf[4]^=1;b=make_frame(buf+a,0x0202,power,14);FEED(buf,a+b);
  assert(stream.bad_header && c.data.good_packets==1 && !c.data.meta[REF27_STATUS].seen);
  puts("PASS 07 bad CRC8 rejected / following valid frame recovered");
  RESET();a=make_frame(buf,0x0201,status,17);buf[a-1]^=1;b=make_frame(buf+a,0x0202,power,14);FEED(buf,a+b);
  assert(stream.bad_crc16 && c.data.good_packets==1 && !c.data.meta[REF27_STATUS].seen);
  puts("PASS 08 bad CRC16 rejected / following valid frame recovered");
  RESET();memset(buf,0x44,17);a=make_frame(buf+17,0x0201,status,17);FEED(buf,17+a);assert(stream.discarded==17 && c.data.good_packets==1);
  puts("PASS 09 leading noise / resynchronization");
  RESET();buf[0]=0xa5;buf[1]=0xff;buf[2]=0xff;buf[3]=0;buf[4]=CRC8_Calc(buf,4,0xff);a=make_frame(buf+5,0x0202,power,14);FEED(buf,5+a);assert(stream.oversized==1 && c.data.good_packets==1);
  puts("PASS 10 oversized header / bounded length");
  RESET();a=make_frame(buf,0x0201,status,17);FEED(buf,a-1);assert(c.data.good_packets==0);RefStream_ResetPartial(&stream);FEED(buf,a);assert(c.data.good_packets==1 && stream.partial_reset==1);
  puts("PASS 11 truncated frame / explicit partial reset");
  RESET();
  const struct {uint16_t id,len; Ref27_Slot_t slot;} packets[]={
    {0x0001,11,REF27_GAME},{0x0002,1,REF27_RESULT},{0x0003,24,REF27_HP},
    {0x0101,8,REF27_EVENTS},{0x0104,3,REF27_WARNING},{0x0105,3,REF27_DART_COUNT},
    {0x0201,17,REF27_STATUS},{0x0202,14,REF27_POWER},{0x0203,12,REF27_POS},
    {0x0204,7,REF27_BUFF},{0x0206,7,REF27_DAMAGE},{0x0207,7,REF27_SHOOT},
    {0x0208,8,REF27_ALLOWANCE},{0x0209,6,REF27_RFID},{0x020a,6,REF27_DART_CLIENT},
    {0x020b,40,REF27_GROUND},{0x020c,2,REF27_RADAR_MARK},{0x020d,14,REF27_SENTRY},
    {0x020e,8,REF27_RADAR},{0x0303,12,REF27_MAP}};
  memset(p,3,sizeof(p));
  for(i=0;i<sizeof(packets)/sizeof(packets[0]);i++) {
    assert(Ref27_Decode(&c.data,packets[i].id,p,packets[i].len,c.now)==1);
    assert(c.data.meta[packets[i].slot].count==1);
    assert(Ref27_Decode(&c.data,packets[i].id,p,packets[i].len-1u,c.now+1)==-1);
    assert(c.data.meta[packets[i].slot].last_ms==c.now);
  }
  assert(c.data.bad_length==20);
  puts("PASS 12 all 20 fixed common-link receive lengths / mismatch rejection");
  RESET();const uint8_t game[11]={0x45,0x34,0x12,8,7,6,5,4,3,2,1};
  assert(Ref27_Decode(&c.data,0x0001,game,11,100)==1);
  assert(c.data.game_status.game_type==5 && c.data.game_status.game_progress==4 && c.data.game_status.stage_remain_time==0x1234 && c.data.game_status.sync_time_stamp==UINT64_C(0x0102030405060708));
  const uint8_t hp[24]={1,0,2,0,3,0,4,0,0xfe,0xff,6,0,7,0,8,0,9,0,10,0,11,0,12,0};
  assert(Ref27_Decode(&c.data,0x0003,hp,24,100)==1 && c.data.game_robot_hp.damage_difference==-2 && c.data.game_robot_hp.ally_control_degree==11);
  const uint8_t ev[8]={1,2,3,4,5,6,7,8};assert(Ref27_Decode(&c.data,0x0101,ev,8,100)==1 && c.data.field_event.event_data_2==0x08070605u);
  const uint8_t warning[3]={2,103,5};assert(Ref27_Decode(&c.data,0x0104,warning,3,100)==1 && c.data.warning.offending_robot_id==103 && c.data.warning.count==5);
  const uint8_t buff[7]={1,0x34,0x12,3,4,0x78,0x56};assert(Ref27_Decode(&c.data,0x0204,buff,7,100)==1 && c.data.robot_buff.cooling_acc==0x1234 && c.data.robot_buff.attack_buff==0x5678);
  const uint8_t rfid[6]={1,2,3,4,5,6};assert(Ref27_Decode(&c.data,0x0209,rfid,6,100)==1 && c.data.rfid.rfid_status_2==0x0605);
  puts("PASS 13 independent field offset fixtures / signed and bitfield decoding");
  RESET();Ref27_Decode(&c.data,0x0201,status,17,100);Ref27_Decode(&c.data,0x0202,power,14,100);
  assert(Ref27_CoreFresh(&c.data,600)&&!Ref27_CoreFresh(&c.data,601));
  Ref27_Decode(&c.data,0x0001,game,11,1000);assert(Ref27_LinkFresh(&c.data,1000)&&!Ref27_CoreFresh(&c.data,1000));
  Ref27_Decode(&c.data,0x0201,status,17,1100);assert(!Ref27_CoreFresh(&c.data,1100));
  Ref27_Decode(&c.data,0x0202,power,14,1100);assert(Ref27_CoreFresh(&c.data,1100));
  Ref27_Invalidate(&c.data);assert(!Ref27_LinkFresh(&c.data,1100)&&!Ref27_CoreFresh(&c.data,1100));
  puts("PASS 14 independent 500ms core freshness / link cannot refresh stale data");
  RESET();Ref27_Decode(&c.data,0x0201,status,17,UINT32_MAX-10);Ref27_Decode(&c.data,0x0202,power,14,UINT32_MAX-10);assert(Ref27_CoreFresh(&c.data,20));
  memcpy(p,status,17);p[0]=103;assert(Ref27_Decode(&c.data,0x0201,p,17,21)==1&&!Ref27_CoreFresh(&c.data,21));
  p[0]=2;assert(Ref27_Decode(&c.data,0x0201,p,17,22)==-1&&!c.data.meta[REF27_STATUS].seen);
  puts("PASS 15 clock wrap, robot ID change and reserved ID rejection");
  RESET();memset(p,0x7f,sizeof(p));a=make_frame(buf,0x0301,p,118);assert(a==127);for(i=0;i<a;i+=7)FEED(buf+i,(a-i<7?a-i:7));assert(c.data.interaction_len==118&&stream.used==0);assert(Ref27_Decode(&c.data,0x0301,p,5,100)==-1);
  puts("PASS 16 max 127-byte common frame and variable 0x0301 length");
  uint16_t client;assert(Ref27_ClientID(3,&client)&&client==0x103);assert(Ref27_ClientID(103,&client)&&client==0x167);assert(!Ref27_ClientID(2,&client)&&!Ref27_ClientID(107,&client));
  const uint16_t subs[]={0x0100,0x0101,0x0102,0x0103,0x0104,0x0110};const uint16_t lens[]={2,15,30,75,105,45};
  for(i=0;i<6;i++) {
    memset(buf,0,sizeof(buf));a=Ref27_BuildInteraction(buf,subs[i],103,0x167,lens[i],17);
    assert(a==lens[i]+15u && RefStream_U16(buf+1)==lens[i]+6u && RefStream_U16(buf+5)==0x0301 && RefStream_U16(buf+7)==subs[i]);
    assert(RefStream_U16(buf+9)==103 && RefStream_U16(buf+11)==0x167 && buf[3]==17);
    assert(buf[4]==CRC8_Calc(buf,4,0xff) && RefStream_U16(buf+a-2)==CRC16_Calc(buf,a-2,0xffff));
    assert(Ref27_BuildInteraction(buf,subs[i],103,0x103,lens[i],17)==0);
    assert(Ref27_BuildInteraction(buf,subs[i],103,0x167,lens[i]+1,17)==0);
  }
  puts("PASS 17 all six 0x0301 UI packet variants / client ID, length, CRC");
  const uint8_t name[3]={'A','B','C'};memset(buf,0,sizeof(buf));
  Ref27_EncodeFigure(buf,name,1,2,3,4,5,6,7,8,9,10,11,12);
  const uint8_t expect[15]={65,66,67,0xd1,0x50,0x01,0x03,7,0x20,0x20,0x01,10,0x2c,0x80,0x01};
  assert(memcmp(buf,expect,15)==0);
  puts("PASS 18 15-byte UI figure wire bit layout (literal fixture)");
  for(j=0;j<2000;j++){RESET();for(i=0;i<sizeof(noise);i++)noise[i]=(uint8_t)rand();FEED(noise,sizeof(noise));assert(stream.used<REF_STREAM_MAX_FRAME);}
  puts("PASS 19 randomized input bounds (2,048,000 bytes)");
  return 0;
}
