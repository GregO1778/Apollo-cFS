#include <assert.h>
#include "../original/agc_host.c"
int main(int argc,char **argv){
 assert(argc==2 && cpu_load(argv[1])==0);

 /* Fast CDU requests are valid only on the three IMU counters. */
 assert(cpu_pulse(032,021)==0 && cpu_pulse(033,023)==0);
 assert(cpu_pulse(035,021)==-1 && cpu_pulse(037,023)==-1);
 assert(cpu_pulse(032,020)==-1 && cpu_pulse(032,022)==-1);
 /* PIPA negative increments use one's-complement MINC, not CDU wrap. */
 cpu.Erasable[0][037]=0;
 assert(cpu_pulse(037,2)==0 && cpu.Erasable[0][037]==077776);
 assert(cpu_pulse(037,0)==0 && cpu.Erasable[0][037]==077777);
 assert(cpu_load(argv[1])==0);
 assert(cpu_wire_enable(1)==0 && cpu_wire_enable(1)==-1);
 assert(cpu_input(031,077777)==0);
 assert(cpu_input_bit(031,8,0)==0 && cpu_input_read(031)==077377);
 assert(cpu_input(0166,077776)==0 && cpu_input(0167,2)==0 && cpu_input(0170,3)==0);
 assert(cpu.Erasable[0][042]==0);
 ChannelOutput(&cpu,013,0200);assert(cpu.Erasable[0][042]==0);
 ChannelOutput(&cpu,013,0600);assert(cpu.Erasable[0][042]==077776 && cpu.Erasable[0][043]==2 && cpu.Erasable[0][044]==3);
 assert(cpu_set_vehicle(1)==0);assert(cpu_input(0166,4)==0);
 ChannelOutput(&cpu,013,0600);assert(cpu.Erasable[0][042]==077776);
 assert(cpu_input(0173,012345)==0 && cpu.Erasable[0][RegINLINK]==012345 && cpu.InterruptRequests[7]);
 unsigned a,v;unsigned long long c,s;unsigned count=0;
 while(cpu_wire_pop(&a,&v,&c,&s)==1){assert(s==++count);}
 assert(count==7);
 assert(cpu_load(argv[1])==0 && LastRhcPitch==0 && LastRhcYaw==0 && LastRhcRoll==0);
 assert(cpu_wire_enable(1)==0);
 for(int i=0;i<WIRE_CAPACITY;i++)ChannelOutput(&cpu,0177,1);
 assert(cpu_wire_pop(&a,&v,&c,&s)==1 && a==0177 && v==1 && s==1);
 ChannelOutput(&cpu,0177,1);ChannelOutput(&cpu,0177,1);
 assert(cpu_wire_pop(&a,&v,&c,&s)==-1 && cpu_step(1)==-1);
 puts("PASS: RHC request gating, CM isolation, uplink, contacts, repeated events, overflow and reset");
 return 0;
}
