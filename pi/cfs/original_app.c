/* One independently linked app per original computer. GPL-2.0-or-later.
 * Linux targets use hidden symbols plus -Bsymbolic so legacy emulator globals
 * in the two AGC app images cannot bind to the other app's definitions.
 */
#include "original_bus.h"
#include <string.h>
#include <stdio.h>
#ifndef ORIGINAL_ENTRY
#define ORIGINAL_ENTRY ORIG_LM_Main
#define ORIGINAL_NAME "ORIG_LM"
#define ORIGINAL_IMAGE "/cf/Luminary210.bin"
#define ORIGINAL_COMMAND 0x18D0
#define ORIGINAL_TELEMETRY 0x08D0
#define ORIGINAL_CLOCK_NUM 1024000
#define ORIGINAL_CLOCK_DEN 12
#define ORIGINAL_AGC 1
#endif
#if ORIGINAL_AGC || ORIGINAL_AGS
extern int cpu_retained_reset(void);
extern int cpu_core_lost(void);
extern int cpu_core_erase(void);
extern int cpu_core_restart(const char *);
#endif
extern int cpu_load(const char *);
extern int cpu_step(int);
extern int cpu_input(int,int);
extern int cpu_input_bit(int,int,int);
extern int cpu_input_read(int);
extern int cpu_wire_enable(int);
extern int cpu_wire_pop(unsigned *,unsigned *,unsigned long long *,unsigned long long *);
extern unsigned long long cpu_cycles(void);
extern const char *cpu_status(void);
#if ORIGINAL_AGC
extern int cpu_pulse(int,int);
extern int cpu_set_vehicle(int);
extern int cpu_radar(int,int,int,int);
extern int cpu_radar_resolver(int,int);
extern int cpu_navigation_enable(int);
extern int cpu_navigation_pop(unsigned *,unsigned long long *);
extern int cpu_memory(int,int);
#endif
#if ORIGINAL_AGS
extern int cpu_port_packet(int,int);
extern int cpu_input_port(int);
extern int cpu_deda(const char *);
extern int cpu_memory(int,int);
#endif
#if !ORIGINAL_AGC && !ORIGINAL_AGS
extern int cpu_selector_enable(int);
extern int cpu_resolver_enable(int);
extern int cpu_resolver_sample(int,int);
extern int cpu_interrupt_enable(int);
extern int cpu_interrupt_source(int,int);
extern int cpu_selector_pop(unsigned *,unsigned *,unsigned long long *,unsigned long long *);
#endif
static CFE_SB_PipeId_t Pipe;
static uint32 RunStatus, Paused, Fault;
static uint32 CommandCount, RejectedCommands, StepSequence, LastOperation;
static int32 LastAddress, LastValue;
static uint64 TickCount, ActiveTicks;
static unsigned NavigationAvailable, NavigationWord;
#if ORIGINAL_AGC
static unsigned NavigationEnabled;
#endif
#if ORIGINAL_AGC
static unsigned WireBatchCount,WireBatchEmpty;
static unsigned WireBatchAddress[8],WireBatchValue[8];
static unsigned long long WireBatchCycle[8],WireBatchSequence[8];
#endif
static unsigned WireAvailable,WireAddress,WireValue;
static unsigned long long WireCycle,WireSequence;
static int InputRead;
static unsigned long long NavigationCycle;
static char ImagePath[OS_MAX_LOCAL_PATH_LEN];
static void Publish(void){
    OriginalTelemetry packet;
    memset(&packet,0,sizeof(packet));
    CFE_MSG_Init((CFE_MSG_Message_t *)&packet,CFE_SB_ValueToMsgId(ORIGINAL_TELEMETRY),sizeof(packet));
    packet.Cycles=cpu_cycles();packet.SchedulerTicks=TickCount;packet.Paused=Paused;packet.Fault=Fault;
    packet.CommandCount=CommandCount;packet.RejectedCommands=RejectedCommands;packet.StepSequence=StepSequence;
    packet.LastOperation=LastOperation;packet.LastAddress=LastAddress;packet.LastValue=LastValue;
    packet.NavigationAvailable=NavigationAvailable;packet.NavigationWord=NavigationWord;packet.NavigationCycle=NavigationCycle;
    packet.WireAvailable=WireAvailable;packet.WireAddress=WireAddress;packet.WireValue=WireValue;
    packet.WireCycle=WireCycle;packet.WireSequence=WireSequence;packet.InputRead=InputRead;
    const char *state=cpu_status();
#if ORIGINAL_AGC
    char extended[sizeof(packet.State)];size_t length=strlen(state);
    if(length && state[length-1]=='}'){
        int count=snprintf(extended,sizeof(extended),"%.*s,\"cdu\":[%d,%d,%d]}",
            (int)(length-1),state,cpu_memory(0,032),cpu_memory(0,033),cpu_memory(0,034));
        if(count>=0 && (size_t)count<sizeof(extended) && (!strcmp(ORIGINAL_NAME,"ORIG_LM") || !strcmp(ORIGINAL_NAME,"ORIG_CM"))){
            /* Independently checked pinned symbol tables: Artemis matrix starts at
             * 1733, Luminary at 1731. The vector stores and flag agree. */
            const int matrix_offset=!strcmp(ORIGINAL_NAME,"ORIG_CM")?0333:0331;
            count--; /* Replace closing brace with additional read-only fields. */
            count+=snprintf(extended+count,sizeof(extended)-count,",\"pgns_initialization\":{\"reference_matrix_valid\":%d,\"flight_alignment_validated\":false,\"reference_matrix\":[",
                !!(cpu_memory(0,077)&010000));
            for(int i=0;i<18 && count>=0 && (size_t)count<sizeof(extended);i++)
                count+=snprintf(extended+count,sizeof(extended)-count,"%s%d",i?",":"",cpu_memory(3,matrix_offset+i));
            if(count>=0 && (size_t)count<sizeof(extended))count+=snprintf(extended+count,sizeof(extended)-count,"],\"update_request\":%d,\"lm_state_vector\":[",cpu_memory(3,0101));
            for(int i=0;i<14 && count>=0 && (size_t)count<sizeof(extended);i++)
                count+=snprintf(extended+count,sizeof(extended)-count,"%s%d",i?",":"",cpu_memory(3,0226+i));
            if(count>=0 && (size_t)count<sizeof(extended))count+=snprintf(extended+count,sizeof(extended)-count,"],\"csm_state_vector\":[");
            for(int i=0;i<14 && count>=0 && (size_t)count<sizeof(extended);i++)
                count+=snprintf(extended+count,sizeof(extended)-count,"%s%d",i?",":"",cpu_memory(3,0154+i));
            /* Read-only, image-specific navigation parameter and clock words.
             * No generic memory-write or alignment-validity command is exposed. */
            const int cm=!strcmp(ORIGINAL_NAME,"ORIG_CM");
            const char *fields[]={"clock_words","tephem_words","earth_orientation_words",
                                  "libration_words","landing_site_words","planetary_correction_words","ags_transfer_words"};
            const int starts[]={024,01706,01711,cm?02011:02012,cm?02025:02020,01700,02171};
            const int lengths[]={2,3,cm?6:4,6,6,cm?0:6,cm?0:14};
            for(int field=0;field<7 && count>=0 && (size_t)count<sizeof(extended);field++){
                count+=snprintf(extended+count,sizeof(extended)-count,"],\"%s\":[",fields[field]);
                for(int i=0;i<lengths[field] && count>=0 && (size_t)count<sizeof(extended);i++){
                    const int address=starts[field]+i;
                    count+=snprintf(extended+count,sizeof(extended)-count,"%s%d",i?",":"",
                                    cpu_memory(address/0400,address%0400));
                }
            }
            if(count>=0 && (size_t)count<sizeof(extended))count+=snprintf(extended+count,sizeof(extended)-count,"]}}");
        }
        if(count>=0 && (size_t)count<sizeof(extended))state=extended;
        else{Fault=3;Paused=1;packet.Fault=Fault;packet.Paused=Paused;}
    }
#endif
#if ORIGINAL_AGS
    /* Use the existing host port accessor; native library ABI stays unchanged. */
    char extended[sizeof(packet.State)];size_t length=strlen(state);
    if(length && state[length-1]=='}'){
        /* Read-only FP8 diagnostics. Addresses are from the pinned FP8 listing;
         * they describe initialization progress, not validated flight alignment. */
        int count=snprintf(extended,sizeof(extended),"%.*s,\"discrete_inputs\":%d,\"acceleration_inputs\":[%d,%d,%d],\"angle_inputs\":[%d,%d,%d],\"gyro_inputs_xyz\":[%d,%d,%d],\"navigation_initialization\":{\"receive_request\":%d,\"initialize_flag\":%d,\"word_count\":%d,\"data_received_flag\":%d,\"flight_alignment_validated\":false,\"buffer\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d]}}",
            (int)(length-1),state,cpu_input_port(4),cpu_input_port(12),cpu_input_port(13),cpu_input_port(14),
            cpu_input_port(0),cpu_input_port(1),cpu_input_port(2),
            cpu_input_port(11),cpu_input_port(9),cpu_input_port(10),
            cpu_memory(0,0414),cpu_memory(0,0563),cpu_memory(0,0562),cpu_memory(0,0571),
            cpu_memory(0,0240),cpu_memory(0,0241),cpu_memory(0,0242),cpu_memory(0,0243),
            cpu_memory(0,0244),cpu_memory(0,0245),cpu_memory(0,0246),cpu_memory(0,0247),
            cpu_memory(0,0250),cpu_memory(0,0251),cpu_memory(0,0252),cpu_memory(0,0253),
            cpu_memory(0,0254),cpu_memory(0,0255),cpu_memory(0,0256),cpu_memory(0,0257));
        if(count>=2 && (size_t)count<sizeof(extended)){
            count-=2; /* Extend read-only FP8 diagnostics inside the existing object. */
            count+=snprintf(extended+count,sizeof(extended)-count,",\"epoch_words\":[");
            const int addresses[]={0200,0201,0202,0204,0205,0206,0420,0421,0422,0424,0425,0426,0520,0521,0524,0525};
            for(int i=0;i<16 && count>=0 && (size_t)count<sizeof(extended);i++)
                count+=snprintf(extended+count,sizeof(extended)-count,"%s%d",i?",":"",cpu_memory(0,addresses[i]));
            if(count>=0 && (size_t)count<sizeof(extended))count+=snprintf(extended+count,sizeof(extended)-count,"]}}");
        }
        if(count>=0 && (size_t)count<sizeof(extended))state=extended;
        else{Fault=3;Paused=1;packet.Fault=Fault;packet.Paused=Paused;}
    }
#endif
#if ORIGINAL_AGC
    char batched[sizeof(packet.State)];
    if(LastOperation==28){
        size_t length=strlen(state);
        int used=(length && state[length-1]=='}')?snprintf(batched,sizeof(batched),"%.*s,\"wire_batch\":[",(int)(length-1),state):-1;
        for(unsigned i=0;i<WireBatchCount && used>=0 && (size_t)used<sizeof(batched);i++)
            used+=snprintf(batched+used,sizeof(batched)-used,"%s[%u,%u,%llu,%llu]",i?",":"",WireBatchAddress[i],WireBatchValue[i],WireBatchCycle[i],WireBatchSequence[i]);
        if(used>=0 && (size_t)used<sizeof(batched))
            used+=snprintf(batched+used,sizeof(batched)-used,"],\"wire_batch_empty\":%s}",WireBatchEmpty?"true":"false");
        if(used>=0 && (size_t)used<sizeof(batched))state=batched;
        else{Fault=3;Paused=1;packet.Fault=Fault;packet.Paused=Paused;}
    }
#endif
    if(strlen(state)>=sizeof(packet.State)){Fault=3;packet.Fault=Fault;Paused=1;packet.Paused=1;}
    else memcpy(packet.State,state,strlen(state)+1);
    CFE_SB_TimeStampMsg((CFE_MSG_Message_t *)&packet);
    if(CFE_SB_TransmitMsg((CFE_MSG_Message_t *)&packet,true)!=CFE_SUCCESS)
        CFE_EVS_SendEvent(102,CFE_EVS_EventType_ERROR,"%s telemetry failed",ORIGINAL_NAME);
}
static void AdvanceTicks(uint32 ticks){
        ActiveTicks+=ticks;
        const uint64 denominator=(uint64)ORIGINAL_CLOCK_DEN*100;
        const uint64 target=(ActiveTicks*ORIGINAL_CLOCK_NUM+denominator-1)/denominator;
        const uint64 current=cpu_cycles();
        if(target>current && (target-current>1024000 || cpu_step((int)(target-current))<0)){
            Fault=1;Paused=1;CFE_EVS_SendEvent(103,CFE_EVS_EventType_ERROR,"%s engine stopped",ORIGINAL_NAME);
        }
}
static void Tick(void){
    ++TickCount;
    if(!Paused && !Fault)AdvanceTicks(1);
    if(TickCount%10==0)Publish();
}
static void Command(const OriginalCommand *command){
    int result=0;
    ++CommandCount;LastOperation=command->Operation;LastAddress=command->Address;LastValue=command->Value;
#if ORIGINAL_AGC || ORIGINAL_AGS
    if(cpu_core_lost() && command->Operation!=0 && command->Operation!=22 && command->Operation!=15 && command->Operation!=31)result=-1;
    else
#endif
    if(command->Operation==0)Paused=1;
    else if(command->Operation==1 && !Fault)Paused=0;
    else if(command->Operation==12 && !Fault && Paused && !cpu_cycles())result=cpu_wire_enable(1);
    else if(command->Operation==13 && !Fault && Paused){
        int received=cpu_wire_pop(&WireAddress,&WireValue,&WireCycle,&WireSequence);
        WireAvailable=received==1;
        if(received<0){Fault=5;result=-1;}
    }
    else if(command->Operation==14 && !Fault && Paused && command->Address>=0){
        result=cpu_input_bit(command->Address&511,command->Address>>9,command->Value);
    }
    else if(command->Operation==15 && !Fault && Paused){
        InputRead=cpu_input_read(command->Address);if(InputRead<0)result=-1;
    }
#if !ORIGINAL_AGC && !ORIGINAL_AGS
    else if(command->Operation==25 && !Fault && Paused && !cpu_cycles() && command->Address==0)
        result=cpu_resolver_enable(command->Value);
    else if(command->Operation==26 && !Fault && Paused)
        result=cpu_resolver_sample(command->Address,command->Value);
    else if(command->Operation==23 && !Fault && Paused)
        result=cpu_interrupt_source(command->Address,command->Value);
    else if(command->Operation==24 && !Fault && Paused && !cpu_cycles() && command->Address==0)
        result=cpu_interrupt_enable(command->Value);
    else if(command->Operation==19 && !Fault && Paused && !cpu_cycles() && command->Address==0)result=cpu_selector_enable(command->Value);
    else if(command->Operation==20 && !Fault && Paused && command->Address==0 && command->Value==0){
        int received=cpu_selector_pop(&WireAddress,&WireValue,&WireCycle,&WireSequence);
        WireAvailable=received==1;
        if(received<0){Fault=6;result=-1;}
    }
#endif
#if ORIGINAL_AGC || ORIGINAL_AGS
    else if(command->Operation==30 && !Fault && Paused && command->Address==0 && command->Value==0)
        result=cpu_core_erase();
    else if(command->Operation==31 && !Fault && Paused && command->Address==0 && command->Value==0)
        result=cpu_core_restart(ImagePath);
    else if(command->Operation==29 && !Fault && Paused && command->Address==0 && command->Value==0)
        result=cpu_retained_reset();
#endif
    else if(command->Operation==2 && !Fault)result=cpu_input(command->Address,command->Value);
    else if(command->Operation==6 && !Fault && Paused && command->Value==2 && command->Address>0){
        /* One sequenced 20 ms slice. Duplicate delivery cannot advance twice. */
        if((uint32)command->Address==StepSequence+1){
            AdvanceTicks(2);
            if(!Fault)StepSequence=(uint32)command->Address;else result=-1;
        }else if((uint32)command->Address!=StepSequence)result=-1;
    }
#if ORIGINAL_AGS
    else if(command->Operation==22 && !Fault && Paused && command->Value==0 &&
            command->Address>=0 && command->Address<=07777){
        /* Read-only full retained core. Valid signed host words are data,
         * not errors; the address guard establishes read validity. */
        InputRead=(unsigned)cpu_memory(0,command->Address)&0777777;
    }
    else if(command->Operation==4 && !Fault)result=cpu_port_packet(command->Address,command->Value);
    else if(command->Operation==10 && !Fault && Paused && command->Address>=0 && command->Address<=0777 && command->Value>=-99999 && command->Value<=99999){
        char digits[10];int value=command->Value;
        snprintf(digits,sizeof(digits),"%03o%c%05d",(unsigned)command->Address,value<0?'1':'0',value<0?-value:value);
        result=cpu_deda(digits);
    }
    else if(command->Operation==16 && !Fault && Paused && command->Address>=0 && command->Address<=0777 && command->Value==0){
        char digits[4];snprintf(digits,sizeof(digits),"%03o",(unsigned)command->Address);
        result=cpu_deda(digits);
    }
    else if(command->Operation==17 && !Fault && Paused && command->Address>=0 && command->Address<=0777 && command->Value>=0 && command->Value<=199999){
        /* Sign is separate from magnitude so -00000 survives transport. */
        char digits[10];snprintf(digits,sizeof(digits),"%03o%c%05d",(unsigned)command->Address,
            command->Value>=100000?'1':'0',command->Value%100000);
        result=cpu_deda(digits);
    }
#endif
#if ORIGINAL_AGC
    else if(command->Operation==22 && !Fault && Paused && command->Value==0 &&
            command->Address>=0 && command->Address<04000){
        /* Read-only physical erasable address. No bank-switch state changes,
         * fixed-memory access or memory-write command is provided. */
        InputRead=(unsigned)cpu_memory(command->Address/0400,command->Address%0400)&0177777;
    }
    else if(command->Operation==8 && !Fault && Paused){
        /* Attach at a paused barrier after initialization. Repeated attachment
         * must not clear a pending word or unread capture queue. */
        if(!NavigationEnabled){
            result=cpu_navigation_enable(1);
            if(!result)NavigationEnabled=1;
        }
    }
    else if(command->Operation==9 && !Fault && Paused){
        int received=cpu_navigation_pop(&NavigationWord,&NavigationCycle);
        NavigationAvailable=received==1;
        if(received<0){Fault=4;result=-1;}
    }
    else if(command->Operation==21 && !Fault && Paused && !strcmp(ORIGINAL_NAME,"ORIG_LM"))
        result=cpu_radar_resolver(command->Address,command->Value);
    else if(command->Operation==11 && !Fault && Paused && !strcmp(ORIGINAL_NAME,"ORIG_CM") &&
            (command->Address==035 || command->Address==036) && command->Value>=-8 && command->Value<=8){
        int count=command->Value<0?-command->Value:command->Value;
        for(int i=0;i<count && !result;i++)result=cpu_pulse(command->Address,command->Value<0?3:1);
    }
    else if(command->Operation==28 && !Fault && Paused && command->Address==0 && command->Value==0){
        WireBatchCount=0;WireBatchEmpty=0;
        while(WireBatchCount<8){
            unsigned i=WireBatchCount;
            int received=cpu_wire_pop(&WireBatchAddress[i],&WireBatchValue[i],&WireBatchCycle[i],&WireBatchSequence[i]);
            if(received<0){Fault=5;result=-1;break;}
            if(!received){WireBatchEmpty=1;break;}
            ++WireBatchCount;
        }
    }
    else if(command->Operation==27 && !Fault && Paused && command->Address>=032 && command->Address<=034 &&
            command->Value>=-128 && command->Value<=128){
        /* Same ordered fast-CDU pulses as individual commands, at one paused
         * physical boundary. No CPU step or counter-memory assignment. */
        int count=command->Value<0?-command->Value:command->Value;
        for(int i=0;i<count && !result;i++)result=cpu_pulse(command->Address,command->Value<0?023:021);
    }
    else if(command->Operation==7 && !Fault && command->Address>=037 && command->Address<=041 && command->Value>=-1000 && command->Value<=1000){
        int count=command->Value<0?-command->Value:command->Value;
        for(int i=0;i<count && !result;i++)result=cpu_pulse(command->Address,command->Value<0?2:0);
    }
    else if(command->Operation==5 && !Fault && command->Address>=0 && command->Address<=31)
        result=cpu_radar(command->Address&7,command->Value,(command->Address>>3)&1,(command->Address>>4)&1);
    else if(command->Operation==3 && !Fault && command->Address>=032 && command->Address<=041 &&
            (command->Value==0 || command->Value==1 || command->Value==2 || command->Value==3 ||
             (command->Address<=034 && (command->Value==021 || command->Value==023))))
        result=cpu_pulse(command->Address,command->Value);
#endif
    else result=-1;
    if(result){++RejectedCommands;CFE_EVS_SendEvent(104,CFE_EVS_EventType_ERROR,"%s rejected input",ORIGINAL_NAME);}
    Publish();
}
__attribute__((visibility("default"))) void ORIGINAL_ENTRY(void){
    CFE_Status_t status;CFE_SB_Buffer_t *buffer;CFE_SB_MsgId_t id;CFE_MSG_Size_t size;
    RunStatus=CFE_ES_RunStatus_APP_RUN;Paused=1;Fault=0;TickCount=ActiveTicks=0;
#if ORIGINAL_AGC
    NavigationEnabled=0;
#endif
    CommandCount=RejectedCommands=StepSequence=LastOperation=0;LastAddress=LastValue=0;
    status=CFE_EVS_Register(NULL,0,CFE_EVS_EventFilter_BINARY);
    if(status==CFE_SUCCESS)status=OS_TranslatePath(ORIGINAL_IMAGE,ImagePath);
    if(status==CFE_SUCCESS && cpu_load(ImagePath)!=0)status=-1;
#if ORIGINAL_AGC
    if(status==CFE_SUCCESS && cpu_set_vehicle(!strcmp(ORIGINAL_NAME,"ORIG_CM")))status=-1;
#endif
    if(status==CFE_SUCCESS)status=CFE_SB_CreatePipe(&Pipe,32,ORIGINAL_NAME);
    if(status==CFE_SUCCESS)status=CFE_SB_Subscribe(CFE_SB_ValueToMsgId(ORIGINAL_COMMAND),Pipe);
    if(status==CFE_SUCCESS)status=CFE_SB_Subscribe(CFE_SB_ValueToMsgId(ORIGINAL_TICK_MID),Pipe);
    if(status!=CFE_SUCCESS){
        CFE_ES_WriteToSysLog("%s original-engine startup failed: %ld\n",ORIGINAL_NAME,(long)status);
        RunStatus=CFE_ES_RunStatus_APP_ERROR;
    }else{Publish();CFE_EVS_SendEvent(101,CFE_EVS_EventType_INFORMATION,"%s original image loaded; paused",ORIGINAL_NAME);}
    while(CFE_ES_RunLoop(&RunStatus)){
        status=CFE_SB_ReceiveBuffer(&buffer,Pipe,CFE_SB_PEND_FOREVER);
        if(status!=CFE_SUCCESS){RunStatus=CFE_ES_RunStatus_APP_ERROR;break;}
        if(CFE_MSG_GetMsgId(&buffer->Msg,&id)!=CFE_SUCCESS || CFE_MSG_GetSize(&buffer->Msg,&size)!=CFE_SUCCESS)continue;
        if(CFE_SB_MsgIdToValue(id)==ORIGINAL_TICK_MID && size==sizeof(CFE_MSG_CommandHeader_t))Tick();
        else if(CFE_SB_MsgIdToValue(id)==ORIGINAL_COMMAND && size==sizeof(OriginalCommand))Command((const OriginalCommand *)buffer);
    }
    CFE_ES_ExitApp(RunStatus);
}
