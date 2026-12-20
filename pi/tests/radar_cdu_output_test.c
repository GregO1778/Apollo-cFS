/* Executed CPU/peripheral contract; no simulated flight calibration. */
#include <stdio.h>
#include "../original/agc_host.c"
#define CHECK(x) do { if(!(x)){fprintf(stderr,"failed line %d: %s\\n",__LINE__,#x);return 1;} } while(0)
int main(int argc,char **argv){
 CHECK(argc==2);
 for(int cm=0;cm<2;cm++){
  CHECK(cpu_load(argv[1])==0);CHECK(cpu_set_vehicle(cm)==0);
  cpu.Erasable[0][0100]=0100;cpu.Erasable[0][RegZ]=0100;cpu.AllowInterrupt=0;
  cpu.Erasable[0][RegOPTX]=01234;cpu.Erasable[0][RegOPTY]=0567;
  cpu.Erasable[0][RegOPTXCMD]=7;cpu.Erasable[0][RegOPTYCMD]=077772;
  cpu.InputChannel[014]=06000;CHECK(cpu_wire_enable(1)==0);
  CHECK(cpu_step(1)==1);
  CHECK(cpu.Erasable[0][RegOPTX]==01234 && cpu.Erasable[0][RegOPTY]==0567);
  CHECK(cpu.Erasable[0][RegOPTXCMD]==0 && cpu.Erasable[0][RegOPTYCMD]==0);
  unsigned port,value;unsigned long long cycle,sequence;int shaft=0,trunnion=0;
  while(cpu_wire_pop(&port,&value,&cycle,&sequence)==1){
   if(port==0172){CHECK(value==7);shaft++;}
   if(port==0171){CHECK(value==077772);trunnion++;}
  }
  CHECK(shaft==1 && trunnion==1);
  CHECK(cpu_step(20)==20);
  while(cpu_wire_pop(&port,&value,&cycle,&sequence)==1)CHECK(port!=0171 && port!=0172);
  cpu.InputChannel[014]=0;
  cpu.Erasable[0][RegOPTXCMD]=3;cpu.Erasable[0][RegOPTYCMD]=4;
  CHECK(cpu_step(20)==20);
  CHECK(cpu.Erasable[0][RegOPTXCMD]==3 && cpu.Erasable[0][RegOPTYCMD]==4);
  cpu.InputChannel[014]=02000;CHECK(cpu_step(1)==1);
  CHECK(cpu.Erasable[0][RegOPTXCMD]==0 && cpu.Erasable[0][RegOPTYCMD]==4);
  CHECK(cpu.Erasable[0][RegOPTX]==01234 && cpu.Erasable[0][RegOPTY]==0567);
 }
 /* Original Luminary210 RROUT (assembly.log: bank 25,2277), with
  * explicit routine operands. This does not initialize a rendezvous mission. */
 for(int requested=-500;requested<=500;requested+=250){
  CHECK(cpu_load(argv[1])==0);CHECK(cpu_set_vehicle(0)==0);
  cpu.Erasable[0][RegFB]=025<<10;cpu.Erasable[0][RegEB]=0;
  cpu.Erasable[0][RegZ]=02277;cpu.Erasable[0][RegQ]=0100;cpu.AllowInterrupt=0;
  cpu.Erasable[0][RegOPTX]=01234;cpu.Erasable[0][RegOPTY]=0567;
  cpu.InputChannel[012]=2;cpu.InputChannel[014]=0;
  cpu.Erasable[0][0112]=0;cpu.Erasable[0][0113]=0;
  cpu.Erasable[2][0351]=requested<0?(077777^(-requested)):requested;
  cpu.Erasable[2][0352]=requested>0?(077777^requested):(-requested);
  int steps=0;
  while(cpu.Erasable[0][RegZ]!=0100 && steps++<500)CHECK(cpu_step(1)==1);
  CHECK(steps<500);
  int limit=requested>384?384:requested< -384?-384:requested;
  int trunnion=cpu.Erasable[0][0112],shaft=cpu.Erasable[0][0113];
  if(trunnion&040000)trunnion=-(trunnion^077777);
  if(shaft&040000)shaft=-(shaft^077777);
  CHECK(trunnion==limit && shaft== -limit);
  CHECK(cpu.Erasable[0][RegOPTX]==01234 && cpu.Erasable[0][RegOPTY]==0567);
  CHECK((cpu.InputChannel[014]&06000)==06000);
  CHECK(rr_error[0]==-limit && rr_error[1]==limit);
  long long before_s=rr_error[0],before_t=rr_error[1];
  CHECK(cpu_step(20)==20);
  CHECK(rr_error[0]==before_s && rr_error[1]==before_t);
  CpuWriteIO(&cpu,012,1);
  CHECK(rr_error[0]==0 && rr_error[1]==0 && rr_zero_count==1);
  CHECK(cpu_radar_resolver(036,10)==0 && cpu.Erasable[0][036]==01234);
  CpuWriteIO(&cpu,012,2);
  CHECK(cpu_radar_resolver(036,128)==0 && cpu.Erasable[0][036]==01234+128);
  CHECK(cpu_radar_resolver(035,-128)==0 && cpu.Erasable[0][035]==0567-128);
  CHECK(cpu_radar_resolver(034,1)==-1 && cpu_radar_resolver(035,129)==-1);
  CHECK(cpu_set_vehicle(1)==0 && cpu_radar_resolver(035,1)==-1);

 }
 puts("PASS: preserved LM/CM input angles, drive gating, single drain, original RROUT signed limits");
 return 0;
}
