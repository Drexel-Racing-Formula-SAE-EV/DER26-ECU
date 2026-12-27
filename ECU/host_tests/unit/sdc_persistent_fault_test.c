/* sdc_persistent_fault_test.c. Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include "logic/faults/ecu_safety.h"
static int fails;
#define CHECK(c,msg) do{ if(!(c)){printf("FAIL %s\n",msg);fails++;} }while(0)
static bool run(ecu_persistent_fault_t *f, uint32_t *t, uint32_t ms, bool fault){ bool r=true; for(uint32_t i=0;i<ms;i+=10){ r=ecu_persistent_fault_update(f,fault,*t,1000,250); *t+=10;} return r; }
int main(void){
  ecu_persistent_fault_t f; uint32_t t=0xFFFFF000u; /* also crosses 32-bit wrap */
  ecu_persistent_fault_init(&f,t);
  CHECK(run(&f,&t,500,true)==true,"boot: starts tripped while faulted");
  CHECK(run(&f,&t,240,false)==true,"boot: needs 250 ms health to release");
  CHECK(run(&f,&t,20,false)==false,"boot: releases after 250 ms health");
  CHECK(run(&f,&t,990,true)==false,"single 990 ms fault does not trip");
  run(&f,&t,300,false);
  CHECK(run(&f,&t,1010,true)==true,"1 s persistent fault trips");
  run(&f,&t,300,false);
  bool tripped=false; for(int k=0;k<8;k++){ run(&f,&t,200,false); tripped|=run(&f,&t,200,true);} 
  CHECK(tripped,"200/200 ms flapping fault trips");
  CHECK(run(&f,&t,100,false)==true,"flapping: still tripped inside recovery window");
  printf(fails?"SDC FILTER TEST FAILED\n":"SDC FILTER TEST PASSED\n"); return fails!=0; }
