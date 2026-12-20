/* Local development ground bridge, GPL-2.0-or-later. No cFE ABI on the wire. */
#include "original_bus.h"
#include <stdio.h>
#include <string.h>
static int32 ReadSigned(const unsigned char *p){
    uint32 u=((uint32)p[0]<<24)|((uint32)p[1]<<16)|((uint32)p[2]<<8)|p[3];
    return (int32)((int64)u-(u&0x80000000u?4294967296LL:0));
}
void ORIGINAL_IO_AppMain(void){
    static const char *names[]={"LM","CM","AGS","LVDC"};
    uint32 run=CFE_ES_RunStatus_APP_RUN;CFE_Status_t status;CFE_SB_PipeId_t pipe;
    CFE_SB_Buffer_t *buffer;osal_id_t fd;bool opened=false;OS_SockAddr_t local,remote,destination;
    unsigned char packet[8192];
    status=CFE_EVS_Register(NULL,0,CFE_EVS_EventFilter_BINARY);
    if(status==CFE_SUCCESS)status=CFE_SB_CreatePipe(&pipe,32,"ORIGINAL_IO");
    for(int i=0;i<4 && status==CFE_SUCCESS;i++)status=CFE_SB_Subscribe(CFE_SB_ValueToMsgId(0x08D0+i),pipe);
    if(status==CFE_SUCCESS){status=OS_SocketOpen(&fd,OS_SocketDomain_INET,OS_SocketType_DATAGRAM);opened=status==OS_SUCCESS;}
    if(status==CFE_SUCCESS)status=OS_SocketAddrInit(&local,OS_SocketDomain_INET);
    if(status==CFE_SUCCESS)status=OS_SocketAddrFromString(&local,"127.0.0.1");
    if(status==CFE_SUCCESS)status=OS_SocketAddrSetPort(&local,8052);
    if(status==CFE_SUCCESS)status=OS_SocketBind(fd,&local);
    if(status==CFE_SUCCESS){destination=local;status=OS_SocketAddrSetPort(&destination,5013);}
    if(status!=CFE_SUCCESS)run=CFE_ES_RunStatus_APP_ERROR;
    while(CFE_ES_RunLoop(&run)){
        for(int i=0;i<32;i++){
            int32 n=OS_SocketRecvFrom(fd,packet,sizeof(packet),&remote,0);
            if(n<0)break;
            if(n!=16 || memcmp(packet,"APO2",4) || packet[4]>3 || packet[5]>31 || packet[6] || packet[7])continue;
            if(packet[5]==18){
                /* Executive-owned unload/reload clears emulator library statics.
                 * This is not a cpu_load() call into an already-running engine. */
                CFE_ES_AppId_t app;char app_name[32];
                snprintf(app_name,sizeof(app_name),"ORIG_%s",names[packet[4]]);
                status=(ReadSigned(packet+8)==0 && ReadSigned(packet+12)==0)?
                    CFE_ES_GetAppIDByName(&app,app_name):CFE_ES_BAD_ARGUMENT;
                if(status==CFE_SUCCESS)status=CFE_ES_RestartApp(app);
                const char *ack=status==CFE_SUCCESS?"{\"restart_requested\":true}":"{\"restart_requested\":false}";
                OS_SocketSendTo(fd,ack,strlen(ack),&remote);
                continue;
            }
            OriginalCommand command;memset(&command,0,sizeof(command));
            CFE_MSG_Init((CFE_MSG_Message_t *)&command,CFE_SB_ValueToMsgId(0x18D0+packet[4]),sizeof(command));
            CFE_MSG_SetFcnCode((CFE_MSG_Message_t *)&command,0);
            command.Operation=packet[5];command.Address=ReadSigned(packet+8);command.Value=ReadSigned(packet+12);
            status=CFE_SB_TransmitMsg((CFE_MSG_Message_t *)&command,true);
            const char *ack=status==CFE_SUCCESS?"{\"queued_on_bus\":true}":"{\"queued_on_bus\":false}";
            OS_SocketSendTo(fd,ack,strlen(ack),&remote);
        }
        /* Bound command ingress latency to one millisecond. The previous 10 ms
         * wait was paid repeatedly by the sequential acknowledged wire protocol. */
        status=CFE_SB_ReceiveBuffer(&buffer,pipe,1);
        /* The cFE timed receive may become OS_CHECK when its deadline expires
         * before reading the queue, producing NO_MESSAGE instead of TIME_OUT. */
        if(status==CFE_SB_TIME_OUT || status==CFE_SB_NO_MESSAGE)continue;
        if(status!=CFE_SUCCESS){
            CFE_EVS_SendEvent(103,CFE_EVS_EventType_ERROR,"ORIG_IO telemetry receive failed: 0x%08lx",(unsigned long)status);
            CFE_ES_WriteToSysLog("ORIG_IO telemetry receive failed: 0x%08lx\n",(unsigned long)status);
            run=CFE_ES_RunStatus_APP_ERROR;break;
        }
        CFE_SB_MsgId_t id;CFE_MSG_Size_t size;
        if(CFE_MSG_GetMsgId(&buffer->Msg,&id)!=CFE_SUCCESS || CFE_MSG_GetSize(&buffer->Msg,&size)!=CFE_SUCCESS || size!=sizeof(OriginalTelemetry))continue;
        uint32 index=CFE_SB_MsgIdToValue(id)-0x08D0;
        const OriginalTelemetry *state=(const OriginalTelemetry *)buffer;
        if(index>3 || !memchr(state->State,0,sizeof(state->State)))continue;
        int length=snprintf((char *)packet,sizeof(packet),"{\"computer\":\"%s\",\"cycles\":%llu,\"scheduler_ticks\":%llu,\"paused\":%u,\"fault\":%u,\"command_count\":%u,\"rejected_commands\":%u,\"step_sequence\":%u,\"last_operation\":%u,\"last_address\":%d,\"last_value\":%d,\"navigation_available\":%u,\"navigation_word\":%u,\"navigation_cycle\":%llu,\"wire_available\":%u,\"wire_address\":%u,\"wire_value\":%u,\"wire_cycle\":%llu,\"wire_sequence\":%llu,\"input_read\":%d,\"state\":%s}",
            names[index],(unsigned long long)state->Cycles,(unsigned long long)state->SchedulerTicks,
            (unsigned)state->Paused,(unsigned)state->Fault,(unsigned)state->CommandCount,(unsigned)state->RejectedCommands,
            (unsigned)state->StepSequence,(unsigned)state->LastOperation,(int)state->LastAddress,(int)state->LastValue,
            (unsigned)state->NavigationAvailable,(unsigned)state->NavigationWord,(unsigned long long)state->NavigationCycle,(unsigned)state->WireAvailable,(unsigned)state->WireAddress,(unsigned)state->WireValue,(unsigned long long)state->WireCycle,(unsigned long long)state->WireSequence,(int)state->InputRead,state->State[0]?state->State:"null");
        if(length>0 && (size_t)length<sizeof(packet))OS_SocketSendTo(fd,packet,(size_t)length,&destination);
    }
    if(opened)OS_close(fd);
    CFE_ES_ExitApp(run);
}
