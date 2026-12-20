/* Execute original Luminary ACDT+C12 with seeded drive requests. */
#include <assert.h>
#include "../original/agc_host.c"
int main(int argc,char **argv){
 assert(argc==2);
 for(int pitch=-1;pitch<=1;pitch++)for(int roll=-1;roll<=1;roll++){
  assert(cpu_load(argv[1])==0);cpu.AllowInterrupt=0;
  cpu.Erasable[0][RegEB]=03000;cpu.Erasable[0][RegFB]=016<<10;
  cpu.Erasable[0][RegZ]=03737;cpu.Erasable[0][RegQ]=0100;
  cpu.Erasable[0][0100]=0100;
  /* NEGUQ/NEGUR are signed unit drive requests for this output routine. */
  cpu.Erasable[6][0101]=pitch<0?077776:pitch;
  cpu.Erasable[6][0103]=roll<0?077776:roll;
  cpu.InputChannel[012]=010020; /* preserve radar position and CDU zero */
  assert(cpu_step(120)==120);
  unsigned expected=010020 | (pitch>0?01000:pitch<0?00400:0) | (roll>0?04000:roll<0?02000:0);
  assert(outputs[012]==expected);
 }
 assert(cpu_input(032,077377)==0);puts(cpu_status());return 0;
}
