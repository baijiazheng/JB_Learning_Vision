#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
/* ASCII command editor. Overflow/gaps discard the ENTIRE line; do not run
 * a truncated command. CRLF is one terminator. Capacity includes NUL. */
#define CONSOLE_LINE_CAPACITY 64u
typedef struct {char text[CONSOLE_LINE_CAPACITY];size_t used;bool discard, skip_lf;} ConsoleLine_t;
typedef enum {CONSOLE_LINE_NONE,CONSOLE_LINE_ECHO,CONSOLE_LINE_ERASE,CONSOLE_LINE_READY,CONSOLE_LINE_REJECT} ConsoleLineEvent_t;
static inline void ConsoleLine_Gap(ConsoleLine_t *l){l->used=0;l->text[0]=0;l->discard=true;l->skip_lf=false;}
static inline void ConsoleLine_Clear(ConsoleLine_t *l){l->used=0;l->text[0]=0;l->discard=false;}
static inline ConsoleLineEvent_t ConsoleLine_Feed(ConsoleLine_t *l,uint8_t c){
  if(c=='\n' && l->skip_lf){l->skip_lf=false;return CONSOLE_LINE_NONE;}
  l->skip_lf=false;
  if(c=='\r' || c=='\n'){
    l->skip_lf=(c=='\r');
    if(l->discard){ConsoleLine_Clear(l);return CONSOLE_LINE_REJECT;}
    l->text[l->used]=0;return CONSOLE_LINE_READY;
  }
  if(l->discard)return CONSOLE_LINE_NONE;
  if(c==8 || c==127){if(l->used){l->text[--l->used]=0;return CONSOLE_LINE_ERASE;}return CONSOLE_LINE_NONE;}
  if(c<32 || c>126 || l->used>=CONSOLE_LINE_CAPACITY-1u){ConsoleLine_Gap(l);return CONSOLE_LINE_NONE;}
  l->text[l->used++]=(char)c;l->text[l->used]=0;return CONSOLE_LINE_ECHO;
}
