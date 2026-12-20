/* Exercise the actual host callback with the pinned engine linked in. */
#include <assert.h>
#include "../original/agc_host.c"
int main(void){
    int selections[]={1,2,4,5,6,7};
    memset(&cpu,0,sizeof(cpu));
    for(unsigned i=0;i<sizeof(selections)/sizeof(selections[0]);i++){
        int sel=selections[i];unsigned mask=radar_good_mask(sel);
        cpu.InputChannel[033]=077777;
        assert(cpu_radar(sel,040123,1,0)==0);
        assert((cpu.InputChannel[033]&mask)==0);
        cpu.InputChannel[013]=sel;
        RequestRadarData(&cpu);
        assert(cpu.Erasable[0][RegRNRAD]==040123);
        assert((cpu.InputChannel[033]&mask)==0);
        RequestRadarData(&cpu);
        assert(cpu.InputChannel[033]&mask);
        assert(cpu.InputChannel[033]&040000); /* unrelated status preserved */
    }
    assert(radar_requests==12&&radar_misses==6);
    assert(cpu_radar(0,1,1,0)==-1);
    assert(cpu_radar(3,1,1,0)==-1);
    assert(cpu_radar(8,1,1,0)==-1);
    assert(cpu_radar(1,0100000,1,0)==-1);
    assert(cpu_radar(1,-1,1,0)==-1);
    assert(cpu_radar(1,1,2,0)==-1);
    assert(cpu_radar(1,1,1,2)==-1);
    assert(cpu_radar(1,077777,1,1)==0);
    assert(cpu.InputChannel[033]&04);
    assert(cpu_radar(7,077777,1,1)==0);
    assert(cpu.InputChannel[033]&0400);
    assert(cpu_radar(7,0,0,0)==0);
    cpu.InputChannel[013]=7;RequestRadarData(&cpu);
    assert(cpu.InputChannel[033]&020);
    puts("Radar host: six selectors, raw sign bit, consumed samples, invalid inputs, active-low status and scale passed.");
    return 0;
}
