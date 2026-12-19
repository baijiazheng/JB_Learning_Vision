/* Host scheduling harness for the actual read-only Task_Ai implementation. */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "device/ai.h"
#include "device/ai_pose_telemetry.h"
#include "task/user_task.h"

Task_Runtime_t task_runtime;
static int pose_queue, cmd_queue, ref_queue, raw_host_queue;
static jmp_buf exit_loop;
static uint32_t tick=0xfffffff0u;
static unsigned cycle,send_calls,poll_calls,reset_calls;
static const uint32_t start_tick=0xfffffff0u;

uint32_t osKernelGetTickCount(void){return tick;}
uint32_t osKernelGetTickFreq(void){return 1000u;}
osStatus_t osMessageQueueReset(osMessageQueueId_t q){assert(q==&raw_host_queue);++reset_calls;return osOK;}
osStatus_t osMessageQueueGet(osMessageQueueId_t q,void *p,uint8_t *prio,uint32_t timeout){
  (void)prio;assert(timeout==0);
  if(q==&pose_queue){
    AI_PoseSample_t s={0};
    if(cycle==0 || cycle==5) return osErrorResource;
    s.quat.q0=1;s.sample_seq=cycle;
    s.sample_ms=tick-(cycle==2?51u:1u);
    memcpy(p,&s,sizeof(s));return osOK;
  }
  assert(q==&cmd_queue || q==&ref_queue);return osErrorResource;
}
osStatus_t osDelayUntil(uint32_t target){
  assert(target==start_tick+4u*(cycle+1u));tick=target;
  if(++cycle==7u)longjmp(exit_loop,1);
  return osOK;
}
int8_t AI_Init(AI_t *ai){assert(ai);return DEVICE_OK;}
void AI_PollUSB(AI_t *ai){assert(ai);++poll_calls;}
int8_t AI_SendPose(const AI_PoseSample_t *s){
  assert(s->sample_seq==cycle && (uint32_t)(tick-s->sample_ms)==1u);
  assert(cycle==1 || cycle==3 || cycle==4 || cycle==6);
  ++send_calls;
  return cycle==3?DEVICE_ERR:DEVICE_OK;
}
int main(void){
  task_runtime.msgq.ai.pose=&pose_queue;
  task_runtime.msgq.cmd.ai=&cmd_queue;
  task_runtime.msgq.referee.ai=&ref_queue;
  task_runtime.msgq.cmd.raw.host=&raw_host_queue;
  if(setjmp(exit_loop)==0) Task_Ai(NULL);
  assert(cycle==7 && send_calls==4 && poll_calls==7 && reset_calls==1);
  puts("PASS actual AI task: 4ms cadence across tick wrap, no empty/stale transmission, no retry of stale sample after busy, no host command publication");
  return 0;
}
