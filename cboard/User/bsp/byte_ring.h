#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
/* Single-core queue; callers serialize access (IRQ/task). All-or-nothing write. */
#define BSP_BYTE_RING_CAPACITY 1024u
typedef struct {
  uint8_t bytes[BSP_BYTE_RING_CAPACITY];
  uint16_t head, used;
} BSP_ByteRing_t;
static inline void BSP_ByteRing_Clear(BSP_ByteRing_t *r) { r->head=0; r->used=0; }
static inline bool BSP_ByteRing_Write(BSP_ByteRing_t *r,const volatile uint8_t *p,size_t n) {
  size_t i; uint16_t tail;
  if(n>BSP_BYTE_RING_CAPACITY-r->used || (n && !p)) return false;
  tail=(uint16_t)((r->head+r->used)%BSP_BYTE_RING_CAPACITY);
  for(i=0;i<n;i++) {r->bytes[tail]=p[i]; tail=(uint16_t)((tail+1u)%BSP_BYTE_RING_CAPACITY);}
  r->used=(uint16_t)(r->used+n); return true;
}
static inline size_t BSP_ByteRing_Read(BSP_ByteRing_t *r,uint8_t *p,size_t n) {
  size_t i;
  if(!p) return 0;
  if(n>r->used) n=r->used;
  for(i=0;i<n;i++) {p[i]=r->bytes[r->head]; r->head=(uint16_t)((r->head+1u)%BSP_BYTE_RING_CAPACITY);}
  r->used=(uint16_t)(r->used-n); return n;
}
