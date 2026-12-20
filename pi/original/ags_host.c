/* Apollo Flight Lab integration, GPL-2.0-or-later. Upstream engine is unmodified. */
#include <stdio.h>
#include <string.h>
#include "electrical_events.h"
#include "aea_engine.h"
static ags_t cpu;
static unsigned telemetry_output_events;
static int core_lost;
/* Read-only FP8 transfer observation at instruction boundaries. A scheduler
 * sample may miss the completion flag before FORMAT consumes its buffer. */
static unsigned nav_receipts;
static int nav_ready,nav_words[16];
static unsigned long long nav_received_cycle,nav_consumed_cycle;
static void nav_reset(void){nav_receipts=0;nav_ready=0;memset(nav_words,0,sizeof(nav_words));nav_received_cycle=nav_consumed_cycle=0;}
static void nav_observe(void){
    /* PGNSD1 sets DEL31 before executing SREX-1: STO 1J1+15.
     * Observe only after that final store, at SREX, not at flag assertion. */
    int ready=cpu.Memory[0562]==16 && (cpu.Memory[0571]&0400000) && cpu.ProgramCounter==0023 && cpu.Memory[0022]==0100257;
    if(ready && !nav_ready){nav_ready=1;nav_receipts++;memcpy(nav_words,cpu.Memory+0240,sizeof(nav_words));nav_received_cycle=cpu.CycleCounter;nav_consumed_cycle=0;}
    if(!(cpu.Memory[0571]&0400000) && nav_ready && nav_receipts){nav_consumed_cycle=cpu.CycleCounter;nav_ready=0;}
}

static int core_boot_image[MEM_SIZE];
int cpu_core_lost(void){return core_lost;}
static unsigned long long writes;
unsigned long long cpu_cycles(void){return cpu.CycleCounter;}
static int deda[9],deda_count;
static unsigned visits[MEM_SIZE];
int DedaBuffer[9],DedaBufferCount,DedaBufferWanted,DedaBufferReadout,DedaBufferDefault=017;
FILE *rfopen(const char *path,const char *mode){return fopen(path,mode);}
void UnblockSocket(int fd){(void)fd;}
void ChannelOutputAGS(int type,int data){if(type==037)telemetry_output_events|=1;if(type==036)telemetry_output_events|=2;wire_capture((unsigned)type,(unsigned)data,cpu.CycleCounter);if(type==027){memmove(deda,deda+1,8*sizeof(int));deda[8]=(data>>13)&017;deda_count++;}writes++;}
int ChannelInputAGS(ags_t *s){(void)s;return 0;}
void DebuggerHookAGS(ags_t *s){visits[s->ProgramCounter&07777]++;}
int cpu_visits(int address){return address>=0&&address<MEM_SIZE?(int)visits[address]:-1;}
void ChannelRoutineGeneric(void *s,void (*fn)(void *,Client_t *)){(void)s;(void)fn;}
int cpu_load(const char *path){nav_reset();core_lost=0;wire_reset();memset(&cpu,0,sizeof(cpu));memset(visits,0,sizeof(visits));memset(deda,0,sizeof(deda));deda_count=0;writes=0;DedaBufferDefault=0;DedaBufferCount=DedaBufferWanted=DedaBufferReadout=0;int result=aea_engine_init(&cpu,path,NULL);if(!result)memcpy(core_boot_image,cpu.Memory,sizeof(core_boot_image));return result;}
int cpu_deda(const char *digits){if(core_lost)return -1;int n=(int)strlen(digits);if(n!=3&&n!=9)return -1;for(int i=0;i<n;i++){if(digits[i]<'0'||digits[i]>'9')return -1;}for(int i=0;i<n;i++)DedaBuffer[i]=(digits[i]-'0')<<13;DedaBufferCount=DedaBufferWanted=n;DedaBufferReadout=-1;cpu.InputPorts[IO_2040]&=~(n==3?02000:04000);return 0;}
int cpu_deda_digit(int n){return n>=0&&n<9?deda[n]:-1;}
int cpu_deda_count(void){return deda_count;}
/* Match the documented yaAGS SocketAPI_AGS packet-to-hardware mappings. */
int cpu_port_packet(int type,int data){if(core_lost)return -1;
    int port;
    if(data<0 || data>0777777)return -1;
    if(type>=0 && type<=2){
        port=IO_2001+type;
        if(data==0)cpu.InputPorts[port]=0;
        else cpu.InputPorts[port]=(cpu.InputPorts[port]+SignExtendAGS(data)*4)&0377774;
    }else if(type>=011 && type<=016){
        port=type<=013?IO_6002+type-011:IO_6020+type-014;
        cpu.InputPorts[port]=(cpu.InputPorts[port]+SignExtendAGS(data)*0100)&0377700;
    }else if(type==017){
        /* Host backpressure avoids silently overwriting an unread word. */
        if(!(cpu.InputPorts[IO_2020]&0200000))return -2;
        cpu.InputPorts[IO_6200]=data;cpu.InputPorts[IO_2020]&=~0200000;
    }else return -1;
    return 0;
}
int cpu_input_port(int port){return port>=0&&port<NUM_IO?cpu.InputPorts[port]:-1;}
int cpu_step(int cycles){if(core_lost)return -1;if(cycles<0||cycles>1024000)return -1;unsigned long long end=cpu.CycleCounter+cycles;while(cpu.CycleCounter<end){if(wire_fault)return -1;/* The pinned engine conflates the two independent stop flip-flops in
     * OUT 6100/6200. Keep upstream source unchanged and correct only those
     * instruction side effects: OUT 6200 resets output-stop (active-low bit
     * 0100000); OUT 6100 does not supply the external receiver stop pulse.
     * Neither instruction may consume or acknowledge a PGNS downlink word.
     * AEA Programming Reference pp.19/23, Table D; FP8 TME/PGNSDE. */
    int downlink_stop=cpu.InputPorts[IO_2020]&0200000;
    telemetry_output_events=0;aea_engine(&cpu);
    if(telemetry_output_events){
        cpu.InputPorts[IO_2020]=(cpu.InputPorts[IO_2020]&~0200000)|downlink_stop;
        if(telemetry_output_events&1)cpu.InputPorts[IO_2020]|=0100000;
    }
    nav_observe();}return wire_fault?-1:0;}
int cpu_memory(int bank,int offset){(void)bank;if(offset<0||offset>=MEM_SIZE)return -1;return cpu.Memory[offset];}
int cpu_input(int port,int value){if(core_lost)return -1;if(port<0||port>=NUM_IO||value<0||value>0777777)return -1;cpu.InputPorts[port]=value;return 0;}
const char *cpu_status(void){static char json[2048];int n=snprintf(json,sizeof(json),"{\"core_lost\":%d,\"cycles\":%llu,\"pc\":%d,\"a\":%d,\"q\":%d,\"index\":%d,\"overflow\":%d,\"halt\":%d,\"output_writes\":%llu,\"ports\":[",core_lost,(unsigned long long)cpu.CycleCounter,cpu.ProgramCounter,cpu.Accumulator,cpu.Quotient,cpu.Index,cpu.Overflow,cpu.Halt,writes);for(int i=0;i<NUM_IO;i++)n+=snprintf(json+n,sizeof(json)-n,"%s%d",i?",":"",cpu.OutputPorts[i]);n+=snprintf(json+n,sizeof(json)-n,"],\"deda_updates\":%d,\"deda_digits\":[",deda_count);for(int i=0;i<9;i++)n+=snprintf(json+n,sizeof(json)-n,"%s%d",i?",":"",deda[i]);n+=snprintf(json+n,sizeof(json)-n,"],\"deda_input\":%d,\"navigation_receipt\":{\"count\":%u,\"received_cycle\":%llu,\"consumed_cycle\":%llu,\"buffer\":[",cpu.InputPorts[IO_2040],nav_receipts,nav_received_cycle,nav_consumed_cycle);for(int i=0;i<16;i++)n+=snprintf(json+n,sizeof(json)-n,"%s%d",i?",":"",nav_words[i]);snprintf(json+n,sizeof(json)-n,"]}}");return json;}

int cpu_input_read(int port){return port>=0&&port<NUM_IO?cpu.InputPorts[port]:-1;}
int cpu_input_bit(int port,int bit,int level){
    if(bit<0||bit>=18||(level!=0&&level!=1))return -1;
    int previous=cpu_input_read(port);if(previous<0)return -1;
    unsigned mask=1u<<bit;
    return cpu_input(port,(int)(((unsigned)previous&~mask)|(level?mask:0)));
}

/* Engineering retained-memory startup model, derived from aea_engine_init.
 * External clock epoch and memory remain; no image reload or implicit nav valid.
 * Not a claim of transistor-level power-cycle behavior. */
int cpu_retained_reset(void){
    if(core_lost)return -1;
    if(wire_fault || wire_count)return -1;
    nav_reset();
    int opcode=(cpu.Memory[06000]>>12)&076;
    cpu.ProgramCounter=(opcode==040 || opcode==072 || opcode==070)?06000:00001;
    cpu.Accumulator=cpu.Quotient=cpu.Index=cpu.Overflow=cpu.Halt=0;
    cpu.Next20msSignal=cpu.CycleCounter+AEA_PER_SECOND/50;
    memset(cpu.InputPorts,0,sizeof(cpu.InputPorts));
    memset(cpu.OutputPorts,0,sizeof(cpu.OutputPorts));
    cpu.OutputPorts[IO_ODISCRETES]=0777777;
    cpu.InputPorts[IO_2020]=cpu.InputPorts[IO_2040]=0777777;
    memset(deda,0,sizeof(deda));deda_count=0;
    memset(DedaBuffer,0,sizeof(DedaBuffer));DedaBufferCount=DedaBufferWanted=DedaBufferReadout=0;
    return 0;
}

/* Erase all magnetic core, including FP8 instructions. Restoring FP8 is an
 * explicit simulator image-loader operation, not a claim of an in-flight
 * hardware loader or retention of the previous navigation/program state. */
int cpu_core_erase(void){
    if(core_lost || wire_fault || wire_count)return -1;
    nav_reset();memset(cpu.Memory,0,sizeof(cpu.Memory));memset(cpu.OutputPorts,0,sizeof(cpu.OutputPorts));
    cpu.OutputPorts[IO_ODISCRETES]=0777777;core_lost=1;return 0;
}
int cpu_core_restart(const char *path){
    if(!core_lost)return -1;
    ags_t next;memset(&next,0,sizeof(next));
    if(aea_engine_init(&next,path,NULL) || memcmp(next.Memory,core_boot_image,sizeof(core_boot_image)))return -1;
    next.CycleCounter=cpu.CycleCounter;next.Next20msSignal=next.CycleCounter+AEA_PER_SECOND/50;
    nav_reset();cpu=next;memset(deda,0,sizeof(deda));deda_count=0;
    memset(DedaBuffer,0,sizeof(DedaBuffer));DedaBufferCount=DedaBufferWanted=DedaBufferReadout=0;
    core_lost=0;return 0;
}
