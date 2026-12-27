/* fast_current_test.c. Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "drivers/ams_link/ams.h"
/* 0x68C decodes, and never keeps a silent AMS alive. */
int main(void){
  ams_t d; memset(&d,0,sizeof d); ams_init(&d);
  uint8_t f[8]={0xFE,0x0C,1,7,0,0,0,0};
  assert(ams_is_known_can_id(0x68Cu));
  assert(ams_parse_can_frame(&d,0x68Cu,true,8,f,1000));
  assert(d.fast_current_0p1a==-500 && d.fast_current_valid && d.fast_current_sequence==7);
  assert(d.rx_count==0u && d.last_rx_tick==0u);
  assert(!ams_fast_current_fresh(&d,1000,60)); d.current_valid=true;
  assert(ams_fast_current_fresh(&d,1100,100) && !ams_fast_current_fresh(&d,1101,100));
  for(unsigned t=0;t<2000;t+=20) ams_parse_can_frame(&d,0x68Cu,true,8,f,1000+t);
  ams_update_stale(&d,3500); assert(d.stale && !ams_allows_torque(&d));
  f[2]=0; ams_parse_can_frame(&d,0x68Cu,true,8,f,3000); assert(!d.fast_current_valid);
  f[2]=1; f[0]=0x7F; ams_parse_can_frame(&d,0x68Cu,true,8,f,3000); assert(!d.fast_current_valid);
  f[0]=0; ams_parse_can_frame(&d,0x68Cu,true,8,f,3000); assert(d.fast_current_valid);
  assert(!ams_parse_can_frame(&d,0x68Cu,true,4,f,3001) && !d.fast_current_valid);
  puts("PASS 0x68C decode and liveness"); return 0; }
