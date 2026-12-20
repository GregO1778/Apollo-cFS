/* Apollo Flight Lab integration, GPL-2.0-or-later. Upstream engine is unmodified. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "electrical_events.h"
#include "agc_engine.h"
static agc_t cpu;
static int core_lost;
int cpu_core_lost(void){return core_lost;}
int cpu_set_vehicle(int cm){if(cm!=0&&cm!=1)return -1;CmOrLm=cm;return 0;}
static unsigned outputs[512];
static unsigned long long writes;
static unsigned long long cdu_zero_assertions,cdu_zero_cycle;
static unsigned throttle_phase;
static unsigned long long throttle_positive,throttle_negative,throttle_zero;
/* Capture completed 034/035 pairs without changing the upstream engine.
 * Opt-in: independent computer benches need not consume a navigation stream. */
static int nav_enabled, nav_fault;
static unsigned nav_pending, nav_word, nav_head, nav_count;
static unsigned nav_words[64];
static unsigned long long nav_cycles[64];
int cpu_navigation_enable(int enabled){
    if(enabled!=0&&enabled!=1)return -1;
    nav_enabled=enabled;nav_fault=0;nav_pending=nav_head=nav_count=0;return 0;
}
int cpu_navigation_pop(unsigned *word,unsigned long long *cycle){
    if(nav_fault)return -1;
    if(!nav_count)return 0;
    *word=nav_words[nav_head];*cycle=nav_cycles[nav_head];
    nav_head=(nav_head+1)%64;nav_count--;return 1;
}
/* RNRAD is a raw 15-bit radar shift register, not signed AGC arithmetic.
 * Selectors follow Luminary210 P20-P25 INITREAD (printed page 569).
 * Samples are consumed once: absent/stale data must not look like a new echo. */
static unsigned radar_words[8], radar_ready[8];
static unsigned long long radar_requests, radar_misses;
static unsigned radar_last_select;
/* LM RR CDU error-counter state: RROUT outputs signed changes, not angles.
 * Shaft first, trunnion second. Physical converter timing is not inferred. */
static long long rr_error[2];
static unsigned long long rr_zero_count;
static void rr_command(agc_t *s,int channel,int value){
    if(CmOrLm)return;
    if(channel==012){
        if((value&1)&&!(outputs[012]&1))rr_zero_count++;
        if((value&1)||!(value&2))rr_error[0]=rr_error[1]=0;
    }else if((channel==0172||channel==0171) && (s->InputChannel[012]&3)==2){
        unsigned word=(unsigned)value&077777;
        int delta=(word&040000)?-(int)(word^077777):(int)word;
        rr_error[channel==0172?0:1]+=delta;
    }
}

static unsigned radar_good_mask(int select){return select<=2?010:(select==7?020:0200);}
int cpu_radar(int select,int word,int good,int high_scale){if(core_lost)return -1;
    unsigned mask;
    if((select!=1&&select!=2&&select!=4&&select!=5&&select!=6&&select!=7)||word<0||word>077777||(good!=0&&good!=1)||(high_scale!=0&&high_scale!=1))return -1;
    radar_words[select]=(unsigned)word;radar_ready[select]=(unsigned)good;
    mask=radar_good_mask(select);
    cpu.InputChannel[033]=(cpu.InputChannel[033]&~mask)|(good?0:mask);
    /* Scale status is active low; only range selections own scale bits. */
    if(select==1||select==7){mask=select==1?04:0400;cpu.InputChannel[033]=(cpu.InputChannel[033]&~mask)|(high_scale?mask:0);}
    return 0;
}
unsigned long long cpu_cycles(void){return cpu.CycleCounter;}
FILE *rfopen(const char *path,const char *mode){return fopen(path,mode);}
void UnblockSocket(int fd){(void)fd;}
void BacktraceAdd(agc_t *s,int cause){(void)s;(void)cause;}
void ChannelOutput(agc_t *s,int channel,int value){
    /* CounterDINC emits POUT/MOUT/ZOUT on fictitious channel 0255. */
    if(!CmOrLm && channel==0255){
        if(value==015)throttle_positive++;
        else if(value==016)throttle_negative++;
        else if(value==017){throttle_zero++;s->InputChannel[014]&=~010;}
    }
    rr_command(s,channel,value);
    wire_capture((unsigned)channel,(unsigned)value,s->CycleCounter);
    if(channel==012 && (value&020) && !(outputs[012]&020)){
        cdu_zero_assertions++;cdu_zero_cycle=s->CycleCounter;
    }
    /* SocketAPI.c RHC sample-and-hold: the LM requests all three counters. */
    if(channel==013 && (value&0600)==0600 && !CmOrLm){
        s->Erasable[0][042]=LastRhcPitch;s->Erasable[0][043]=LastRhcYaw;s->Erasable[0][044]=LastRhcRoll;
    }
    if(channel==7)s->InputChannel[7]=s->OutputChannel7=value&0160;
    if(channel>=0&&channel<512)outputs[channel]=value;
    writes++;
    if(nav_enabled&&(channel==034||channel==035)){
        if(channel==034){nav_word=((s->InputChannel[013]&0100)?0400000:0)|((value&077777)<<2);nav_pending|=1;}
        else nav_pending|=2;
        if(nav_pending==3){
            if(nav_count==64)nav_fault=1;
            else{unsigned i=(nav_head+nav_count)%64;nav_words[i]=nav_word;nav_cycles[i]=s->CycleCounter;nav_count++;}
            nav_pending=0;
        }
    }
}
int ChannelInput(agc_t *s){(void)s;return 0;}
void ChannelRoutine(agc_t *s){(void)s;}
void ShiftToDeda(agc_t *s,int data){(void)s;(void)data;}
void RequestRadarData(agc_t *s){
    unsigned select=s->InputChannel[013]&7,mask;
    radar_requests++;radar_last_select=select;
    if(select==0||select==3){radar_misses++;return;}
    mask=radar_good_mask((int)select);
    if(!radar_ready[select]){s->InputChannel[033]|=mask;radar_misses++;return;}
    s->Erasable[0][RegRNRAD]=radar_words[select];
    s->InputChannel[033]&=~mask;radar_ready[select]=0;
}
int cpu_load(const char *path){core_lost=0;rr_error[0]=rr_error[1]=0;rr_zero_count=0;throttle_phase=0;throttle_positive=throttle_negative=throttle_zero=0;wire_reset();CmOrLm=0;LastRhcPitch=LastRhcYaw=LastRhcRoll=0;cpu_navigation_enable(0);memset(&cpu,0,sizeof(cpu));memset(outputs,0,sizeof(outputs));memset(radar_words,0,sizeof(radar_words));memset(radar_ready,0,sizeof(radar_ready));radar_requests=radar_misses=radar_last_select=0;writes=cdu_zero_assertions=cdu_zero_cycle=0;return agc_engine_init(&cpu,path,NULL,0);}
const char *cpu_radar_status(void){
    static char json[768];unsigned ready=0;
    for(int i=0;i<8;i++)ready|=radar_ready[i]<<i;
    int n=snprintf(json,sizeof(json),"{\"requests\":%llu,\"misses\":%llu,\"selection\":%u,\"word\":%u,\"ready_mask\":%u,\"samples\":[",radar_requests,radar_misses,radar_last_select,(unsigned)cpu.Erasable[0][RegRNRAD],ready);
    for(int i=0;i<8;i++)n+=snprintf(json+n,sizeof(json)-n,"%s%u",i?",":"",radar_words[i]);
    snprintf(json+n,sizeof(json)-n,"],\"cdu\":{\"error_counts\":[%lld,%lld],\"angles\":[%u,%u],\"zero_assertions\":%llu,\"zero\":%s,\"enabled\":%s}}",
             rr_error[0],rr_error[1],(unsigned)cpu.Erasable[0][036],(unsigned)cpu.Erasable[0][035],rr_zero_count,
             (cpu.InputChannel[012]&1)?"true":"false",(cpu.InputChannel[012]&2)?"true":"false");return json;
}
int cpu_step(int cycles){if(core_lost)return -1;
    if(cycles<0||cycles>1024000)return -1;
    for(int i=0;i<cycles;i++){
        if(wire_fault)return -1;
        agc_engine(&cpu);
        /* Fine torque: one pulse per 3200 Hz clock, including MCTs on which
         * agc_engine returns early to service counters. Resolve edges after
         * the instruction at this MCT; no analog servo/bus timing is inferred.
         * Absolute cycle phase cannot leak from a previous cpu_load. */
        if(!cpu.Standby && (cpu.CycleCounter*3/80)!=((cpu.CycleCounter-1)*3/80)
           && (cpu.InputChannel[014]&01000) && cpu.Erasable[0][RegGYROCTR]>0){
            ChannelOutput(&cpu,0177,((cpu.InputChannel[014]&0740)<<6)|1);
            cpu.Erasable[0][RegGYROCTR]--;
            if(cpu.Erasable[0][RegGYROCTR]==0)cpu.InputChannel[014]&=~01000;
        }
        /* Luminary FRATE: 32 units/centisecond. CPU MCT = 12/1024000 s;
         * therefore exactly 3 throttle clocks per 80 MCTs. No floating drift.
         * This peripheral service does not model counter bus arbitration. */
        throttle_phase+=3;
        if(throttle_phase>=80){throttle_phase-=80;
            if(!CmOrLm && !cpu.Standby && (cpu.InputChannel[014]&010))UnprogrammedIncrement(&cpu,055,4);
        }
    }
    return wire_fault?-1:cycles;
}
int cpu_input(int channel,int value){if(core_lost)return -1;
    if(channel<0||channel>=NUM_CHANNELS||value<0||value>077777)return -1;
    int previous=cpu.InputChannel[channel];
    WriteIO(&cpu,channel,value);
    if(channel==015)cpu.InterruptRequests[5]=1;
    /* SocketAPI.c fictitious hardware ports: uplink and held RHC samples. */
    if(channel==0173){cpu.Erasable[0][RegINLINK]=value;cpu.InterruptRequests[7]=1;}
    if(channel==0166){LastRhcPitch=value;ChannelOutput(&cpu,channel,value);}
    if(channel==0167){LastRhcYaw=value;ChannelOutput(&cpu,channel,value);}
    if(channel==0170){LastRhcRoll=value;ChannelOutput(&cpu,channel,value);}
    /* Channel 016 is the navigation key/mark input. Luminary's KEYRUPT2
     * vector enters MARKRUPT (INTERRUPT_LEAD_INS.agc). A new asserted
     * contact requests the interrupt; release/unchanged levels do not. */
    if(channel==016 && (value&~previous&0177))cpu.InterruptRequests[6]=1;
    return 0;
}
/* Bounded resolver feedback for the LM RR pair, independent of CM optics.
 * Zero inhibits pulses; the flight program itself clears 035/036 after its
 * 20 ms zero interval. The model must subsequently repeat actual angles. */
int cpu_radar_resolver(int counter,int counts){if(core_lost)return -1;
    if(CmOrLm || (counter!=035 && counter!=036) || counts < -128 || counts > 128)return -1;
    if(cpu.InputChannel[012]&1)return 0;
    for(int i=0;i<(counts<0?-counts:counts);i++)UnprogrammedIncrement(&cpu,counter,counts<0?3:1);
    return 0;
}
int cpu_memory(int bank,int offset){if(bank<0||bank>=8||offset<0||offset>=0400)return -1;return cpu.Erasable[bank][offset];}
/* LM THRUST is owned by the timed output service, not external sensor input. */
int cpu_pulse(int counter,int type){if(core_lost)return -1;if(counter<032||counter>060||type<0||(type>6 && !((type==021||type==023)&&counter>=032&&counter<=034))||(!CmOrLm&&counter==055))return -1;UnprogrammedIncrement(&cpu,counter,type);return 0;}
/* Preserve all sixteen register bits without host integer sign extension. */
const char *cpu_status(void){
    static char json[4096];int n=snprintf(json,sizeof(json),"{\"standby\":%u,\"core_lost\":%d,\"cycles\":%llu,\"pc\":%u,\"a\":%u,\"l\":%u,\"q\":%u,\"eb\":%u,\"fb\":%u,\"interrupt\":%d,\"output_writes\":%llu,\"relays\":[",(unsigned)cpu.Standby,core_lost,(unsigned long long)cpu.CycleCounter,(unsigned)(uint16_t)cpu.Erasable[0][RegZ],(unsigned)(uint16_t)cpu.Erasable[0][RegA],(unsigned)(uint16_t)cpu.Erasable[0][RegL],(unsigned)(uint16_t)cpu.Erasable[0][RegQ],(unsigned)(uint16_t)cpu.Erasable[0][RegEB],(unsigned)(uint16_t)cpu.Erasable[0][RegFB],cpu.InIsr,writes);
    for(int i=0;i<16;i++)n+=snprintf(json+n,sizeof(json)-n,"%s%u",i?",":"",(unsigned)cpu.OutputChannel10[i]);
    snprintf(json+n,sizeof(json)-n,"],\"throttle\":{\"positive\":%llu,\"negative\":%llu,\"zero\":%llu,\"counter\":%u,\"active\":%u},\"channel14\":%u,\"channel5\":%u,\"channel6\":%u,\"channel11\":%u,\"channel12\":%u,\"cdu_zero_assertions\":%llu,\"cdu_zero_cycle\":%llu,\"channel13\":%u,\"channel30\":%u,\"channel32\":%u,\"channel33\":%u,\"input31\":%u,\"rhc\":[%u,%u,%u],\"radar\":%s}",throttle_positive,throttle_negative,throttle_zero,(unsigned)cpu.Erasable[0][055],(unsigned)!!(cpu.InputChannel[014]&010),(unsigned)cpu.InputChannel[014],outputs[005],outputs[006],outputs[011],outputs[012],cdu_zero_assertions,cdu_zero_cycle,outputs[013],(unsigned)cpu.InputChannel[030],(unsigned)cpu.InputChannel[032],(unsigned)cpu.InputChannel[033],(unsigned)cpu.InputChannel[031],(unsigned)cpu.Erasable[0][042],(unsigned)cpu.Erasable[0][043],(unsigned)cpu.Erasable[0][044],cpu_radar_status());return json;
}

int cpu_input_read(int port){return port>=0&&port<NUM_CHANNELS?ReadIO(&cpu,port):-1;}
int cpu_input_bit(int port,int bit,int level){
    if(bit<0||bit>=15||(level!=0&&level!=1))return -1;
    int previous=cpu_input_read(port);if(previous<0)return -1;
    unsigned mask=1u<<bit;
    return cpu_input(port,(int)(((unsigned)previous&~mask)|(level?mask:0)));
}

/* Explicit retained-core GOJAM. The caller must keep vehicle controls isolated.
 * Address/value protocol guards live outside this adapter. No clock rewind.
 * Undrained output/navigation packets reject reset, rather than lose evidence. */
/* Legacy upstream-only fixtures have no reset extension and reject it. */
extern void ApolloRetainedGojam(agc_t *) __attribute__((weak));
int cpu_retained_reset(void){
    if(core_lost)return -1;
    if(!ApolloRetainedGojam || wire_fault || wire_count || nav_fault || nav_count || nav_pending || cpu.Standby)return -1;
    /* Engineering estimate: the external downlink timing source survives CPU
     * reset. STARTSUB explicitly waits for its next 20 ms interrupt. The
     * upstream alarm-only GOJAM clears this emulator-owned timer. Preserve an
     * in-flight completion; otherwise schedule a fresh external 20 ms event.
     * No memory cell, CPU epoch or navigation qualification is restored here. */
    unsigned long long completion=cpu.DownruptTimeValid?cpu.DownruptTime:cpu.CycleCounter+AGC_PER_SECOND/50;
    ApolloRetainedGojam(&cpu);
    cpu.DownruptTime=completion;cpu.DownruptTimeValid=1;
    memset(radar_ready,0,sizeof(radar_ready));
    cpu.InputChannel[033]|=010|020|0200;
    return wire_fault?-1:0;
}

/* Explicit erased-erasable engineering fault, not an ordinary power outage.
 * Readback remains available. No execution or sensor mutation until boot. */
int cpu_core_erase(void){
    if(core_lost || wire_fault || wire_count || nav_fault || nav_count || nav_pending || cpu.Standby)return -1;
    memset(cpu.Erasable,0,sizeof(cpu.Erasable));
    memset(outputs,0,sizeof(outputs));memset(radar_ready,0,sizeof(radar_ready));
    core_lost=1;return 0;
}
int cpu_core_restart(const char *path){
    if(!core_lost)return -1;
    agc_t next;memset(&next,0,sizeof(next));
    if(agc_engine_init(&next,path,NULL,0) || memcmp(next.Fixed,cpu.Fixed,sizeof(cpu.Fixed)))return -1;
    next.CycleCounter=cpu.CycleCounter;
    next.DownruptTime=next.CycleCounter+AGC_PER_SECOND/50;next.DownruptTimeValid=1;
    cpu=next;LastRhcPitch=LastRhcYaw=LastRhcRoll=0;
    memset(outputs,0,sizeof(outputs));memset(radar_words,0,sizeof(radar_words));memset(radar_ready,0,sizeof(radar_ready));
    rr_error[0]=rr_error[1]=0;throttle_phase=0;
    core_lost=0;return 0;
}
