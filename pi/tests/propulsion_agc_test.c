/* Synthetic instruction fixture executed by the pinned AGC engine.
 * This tests real WRITE output plumbing, not a Luminary DAP flight mode. */
#include <assert.h>
#include "../original/agc_host.c"
int main(int argc,char **argv){
 assert(argc==2 && cpu_load(argv[1])==0);
 cpu.Erasable[0][0100]=030120; /* CA */
 cpu.Erasable[0][0101]=000006; /* EXTEND */
 cpu.Erasable[0][0102]=001005; /* WRITE 5 */
 cpu.Erasable[0][0103]=030121;
 cpu.Erasable[0][0104]=000006;
 cpu.Erasable[0][0105]=001006;
 cpu.Erasable[0][0106]=030122;
 cpu.Erasable[0][0107]=000006;
 cpu.Erasable[0][0110]=001011;
 cpu.Erasable[0][0111]=000111; /* TC self */
 cpu.Erasable[0][0120]=1;cpu.Erasable[0][0121]=0200;cpu.Erasable[0][0122]=010000;
 cpu.Erasable[0][RegZ]=0100;cpu.AllowInterrupt=0;
 assert(cpu_step(40)==40);
 assert(outputs[5]==1 && outputs[6]==0200 && outputs[011]==010000);
 puts(cpu_status());
 return 0;
}
