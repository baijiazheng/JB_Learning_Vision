#pragma once
/* Receive-only protocol diagnostic. The legacy frame has no SOF. CRC is
 * used to find candidate boundaries for bench diagnostics, never to authorize
 * control. Random data can match a 16-bit CRC by chance. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdbool.h>
#include "protocol.h"
#include "component/crc16.h"
typedef struct {
  uint8_t bytes[sizeof(Protocol_DownPackage_t)];
  size_t used;
  uint32_t valid_frames, crc_rejects;
} AI_USBProbe_t;
static inline void AI_USBProbe_ResetPartial(AI_USBProbe_t *p){p->used=0;}
static inline bool AI_USBProbe_Feed(AI_USBProbe_t *p,uint8_t b,Protocol_DownPackage_t *out){
  p->bytes[p->used++]=b;
  if(p->used<sizeof(p->bytes))return false;
  if(CRC16_Verify(p->bytes,sizeof(p->bytes))){
    memcpy(out,p->bytes,sizeof(*out));p->used=0;++p->valid_frames;return true;
  }
  ++p->crc_rejects;
  memmove(p->bytes,p->bytes+1,sizeof(p->bytes)-1);p->used=sizeof(p->bytes)-1;return false;
}
