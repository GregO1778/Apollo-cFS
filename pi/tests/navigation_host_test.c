#include <assert.h>
#include "../original/agc_host.c"
int main(void){
    unsigned word;unsigned long long cycle;
    memset(&cpu,0,sizeof(cpu));
    cpu.CycleCounter=42;
    ChannelOutput(&cpu,012,020);
    assert(cdu_zero_assertions==1 && cdu_zero_cycle==42);
    ChannelOutput(&cpu,012,020);
    assert(cdu_zero_assertions==1);
    ChannelOutput(&cpu,012,0);
    cpu.CycleCounter=43;
    ChannelOutput(&cpu,012,020);
    assert(cdu_zero_assertions==2 && cdu_zero_cycle==43);
    assert(cpu_navigation_enable(1)==0);
    ChannelOutput(&cpu,034,077776);
    assert(cpu_navigation_pop(&word,&cycle)==0);
    cpu.CycleCounter=123;
    ChannelOutput(&cpu,035,012345);
    assert(cpu_navigation_pop(&word,&cycle)==1);
    assert(word==(077776<<2)&&cycle==123);
    cpu.InputChannel[013]=0100;
    ChannelOutput(&cpu,035,0);
    ChannelOutput(&cpu,034,040001);
    assert(cpu_navigation_pop(&word,&cycle)==1);
    assert(word==(0400000|(040001<<2)));
    assert(cpu_navigation_pop(&word,&cycle)==0);
    for(int i=0;i<65;i++){ChannelOutput(&cpu,034,i);ChannelOutput(&cpu,035,0);}
    assert(cpu_navigation_pop(&word,&cycle)==-1);
    assert(cpu_navigation_enable(0)==0);
    ChannelOutput(&cpu,034,7);ChannelOutput(&cpu,035,0);
    assert(cpu_navigation_pop(&word,&cycle)==0);
    puts("Navigation capture: pair completion, word order, raw bits, timestamps, overflow and disable passed.");
    return 0;
}
