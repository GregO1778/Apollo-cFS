/* Synthetic peripheral fixture; not a Luminary guidance-mode acceptance. */
#include <assert.h>
#include "../original/agc_host.c"
static void initialize(const char *image,int count){
 assert(cpu_load(image)==0);
 cpu.Erasable[0][0100]=0100; /* TC self, isolated erasable test loop. */
 cpu.Erasable[0][RegZ]=0100;cpu.AllowInterrupt=0;
 cpu.Erasable[0][055]=count;cpu.InputChannel[014]=010;
}
int main(int argc,char **argv){
 assert(argc==2);
 initialize(argv[1],3);assert(cpu_wire_enable(1)==0);
 assert(cpu_pulse(055,4)==-1 && cpu.Erasable[0][055]==3);
 assert(cpu_step(26)==26 && throttle_positive==0);
 assert(cpu_step(1)==1 && throttle_positive==1 && cpu.Erasable[0][055]==2);
 assert(cpu_step(53)==53 && throttle_positive==3 && throttle_zero==0);
 assert(cpu_step(27)==27 && throttle_zero==1 && !(cpu.InputChannel[014]&010));
 unsigned a,v;unsigned long long c,s;int count=0;
 while(cpu_wire_pop(&a,&v,&c,&s)==1)if(a==0255){
  assert(v==(count<3?015:017));assert((c==(unsigned[]){27,54,80,107}[count]));count++;
 }
 assert(count==4);
 initialize(argv[1],077774); /* one's-complement -3 */
 for(int i=0;i<107;i++)assert(cpu_step(1)==1);
 assert(throttle_negative==3 && throttle_zero==1 && cpu.Erasable[0][055]==077777);
 initialize(argv[1],077777);assert(cpu_step(27)==27 && throttle_zero==1 && throttle_negative==0);
 initialize(argv[1],0);assert(cpu_step(27)==27 && throttle_zero==1 && throttle_positive==0);
 initialize(argv[1],1000);assert(cpu_set_vehicle(1)==0);
 assert(cpu_step(800)==800 && throttle_positive==0 && cpu.Erasable[0][055]==1000);
 initialize(argv[1],1000);cpu.InputChannel[014]=0;
 assert(cpu_step(800)==800 && throttle_positive==0);
 initialize(argv[1],1000);assert(cpu_step(800)==800 && throttle_positive==30);
 initialize(argv[1],1000);for(int i=0;i<800;i++)assert(cpu_step(1)==1);
 assert(throttle_positive==30 && cpu.Erasable[0][055]==970);
 assert(cpu_load(argv[1])==0 && throttle_positive==0 && throttle_negative==0 && throttle_phase==0);
 /* Execute the unmodified Luminary210 DOIT output sequence with seeded
  * operands. Addresses are pinned by MAIN.agc.symtab; stop before the later
  * weighting computation. This is a routine test, not P63 initialization. */
 for(int sign=0;sign<2;sign++){
  assert(cpu_load(argv[1])==0);
  cpu.Erasable[0][RegEB]=03400;cpu.Erasable[0][RegFB]=031<<10;
  cpu.Erasable[0][RegZ]=02256;cpu.AllowInterrupt=0;
  cpu.Erasable[7][0212]=sign?077767:010; /* PIF +/-8 */
  cpu.Erasable[7][0206]=077777; /* PIFPSET -0 */
  int n=0;while(!(cpu.InputChannel[014]&010) && n++<40)assert(cpu_step(1)==1);
  assert(n<40 && cpu.Erasable[7][0214]==(sign?077767:010));
  /* Continue only the peripheral service with a test loop in erasable. */
  cpu.Erasable[0][0100]=0100;cpu.Erasable[0][RegZ]=0100;
  assert(cpu_step(300)==300);
  assert(throttle_positive==(sign?0:8) && throttle_negative==(sign?8:0));
  assert(throttle_zero==1 && !(cpu.InputChannel[014]&010));
 }
 puts("PASS: signed throttle service, zero termination, exact clocks, partitioning, CM isolation and reset");
}
