/* Wire-only serialization of documented 0x0301 UI packets. */
#ifndef REFEREE_UI_2027_H
#define REFEREE_UI_2027_H
#include "referee_protocol_2027.h"
#include "referee_stream.h"
static inline void Ref27_Put16(uint8_t *p,uint16_t x) {
  p[0]=(uint8_t)x; p[1]=(uint8_t)(x>>8);
}
static inline void Ref27_Put32(uint8_t *p,uint32_t x) {
  p[0]=(uint8_t)x; p[1]=(uint8_t)(x>>8); p[2]=(uint8_t)(x>>16); p[3]=(uint8_t)(x>>24);
}
static inline void Ref27_EncodeFigure(uint8_t *p,const uint8_t *name,
  unsigned op,unsigned type,unsigned layer,unsigned color,unsigned a,unsigned b,
  unsigned width,unsigned x,unsigned y,unsigned c,unsigned d,unsigned e) {
  uint32_t w1=(op&7u)|((type&7u)<<3)|((layer&15u)<<6)|((color&15u)<<10)|((a&511u)<<14)|((b&511u)<<23);
  uint32_t w2=(width&1023u)|((x&2047u)<<10)|((y&2047u)<<21);
  uint32_t w3=(c&1023u)|((d&2047u)<<10)|((e&2047u)<<21);
  memcpy(p,name,3); Ref27_Put32(p+3,w1); Ref27_Put32(p+7,w2); Ref27_Put32(p+11,w3);
}
/* Payload content must already have been placed at p+13; p capacity >=127. */
static inline uint16_t Ref27_BuildInteraction(uint8_t *p,uint16_t sub,uint16_t sender,
                                uint16_t receiver,uint16_t content_len,uint8_t seq) {
  uint16_t total=(uint16_t)(content_len+15u), expected_client;
  if (!p || sender>255u || !Ref27_ClientID((uint8_t)sender,&expected_client) || receiver!=expected_client) return 0;
  switch(sub) {
    case 0x0100: if(content_len!=2u) return 0; break;
    case 0x0101: if(content_len!=15u) return 0; break;
    case 0x0102: if(content_len!=30u) return 0; break;
    case 0x0103: if(content_len!=75u) return 0; break;
    case 0x0104: if(content_len!=105u) return 0; break;
    case 0x0110: if(content_len!=45u) return 0; break;
    default: return 0;
  }
  p[0]=0xa5; Ref27_Put16(p+1,(uint16_t)(content_len+6u)); p[3]=seq;
  p[4]=RefStream_CRC8(p,4); Ref27_Put16(p+5,0x0301);
  Ref27_Put16(p+7,sub); Ref27_Put16(p+9,sender); Ref27_Put16(p+11,receiver);
  Ref27_Put16(p+total-2u,RefStream_CRC16(p,total-2u)); return total;
}
#endif
