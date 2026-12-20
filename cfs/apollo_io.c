/* Linux development-only UDP bridge. It does not assume any cFE header wire layout. */
#include "apollo_bus.h"
#include <math.h>
#include <stdio.h>
static uint32 Read32(const unsigned char *p){return ((uint32)p[0]<<24)|((uint32)p[1]<<16)|((uint32)p[2]<<8)|p[3];}
static void Write32(unsigned char *p,uint32 n){p[0]=(unsigned char)(n>>24);p[1]=(unsigned char)(n>>16);p[2]=(unsigned char)(n>>8);p[3]=(unsigned char)n;}
static int Ingest(const unsigned char *data,size_t size,ApolloCommand *cmd,uint32 *sequence) {
    unsigned n;uint16 crc;char text[96],tail;
    if(size<12 || data[0]!=0xab || data[1]!=0xcd || data[2]!=1 || data[3]!=3)return 0;
    n=((unsigned)data[8]<<8)|data[9];if(n==0 || n>=sizeof(text) || size!=n+12)return 0;
    crc=apollo_crc(data+2,n+8);if(data[n+10]!=(unsigned char)(crc>>8) || data[n+11]!=(unsigned char)crc)return 0;
    memcpy(text,data+10,n);text[n]=0;if(memchr(text,0,n))return 0;
    memset(cmd,0,sizeof(*cmd));
    /* Payload is exactly: NAME A B TEXT. TEXT is '-' when unused. */
    if(sscanf(text,"%15s %lf %lf %15s %c",cmd->Name,&cmd->A,&cmd->B,cmd->Text,&tail)!=4 || !isfinite(cmd->A) || !isfinite(cmd->B))return 0;
    *sequence=Read32(data+4);return 1;
}
void APOLLO_IO_AppMain(void) {
    CFE_SB_PipeId_t pipe;CFE_SB_Buffer_t *buf;CFE_Status_t status;
    uint32 run=CFE_ES_RunStatus_APP_RUN,sequence=0,last=0;bool seen=false;
    osal_id_t fd;bool opened=false;OS_SockAddr_t local,destination,remote;unsigned char packet[8192];
    status=CFE_EVS_Register(NULL,0,CFE_EVS_EventFilter_BINARY);
    if(status==CFE_SUCCESS)status=CFE_SB_CreatePipe(&pipe,16,"APOLLO_IO");
    if(status==CFE_SUCCESS)status=ApolloSubscribe(pipe,APOLLO_STATE_MID);
    if(status==CFE_SUCCESS){status=OS_SocketOpen(&fd,OS_SocketDomain_INET,OS_SocketType_DATAGRAM);opened=status==OS_SUCCESS;}
    if(status==CFE_SUCCESS)status=OS_SocketAddrInit(&local,OS_SocketDomain_INET);
    if(status==CFE_SUCCESS)status=OS_SocketAddrFromString(&local,"127.0.0.1");
    if(status==CFE_SUCCESS)status=OS_SocketAddrSetPort(&local,8060);
    if(status==CFE_SUCCESS)status=OS_SocketBind(fd,&local);
    if(status==CFE_SUCCESS){destination=local;status=OS_SocketAddrSetPort(&destination,5012);}
    if(status!=CFE_SUCCESS)run=CFE_ES_RunStatus_APP_ERROR;
    while(CFE_ES_RunLoop(&run)) {
        int i;
        for(i=0;i<32;++i) {
            ApolloCommand cmd;uint32 incoming,mid=APOLLO_CMD_MID;
            int32 n=OS_SocketRecvFrom(fd,packet,sizeof(packet),&remote,0);
            if(n<0)break;
            if(!Ingest(packet,(size_t)n,&cmd,&incoming))continue;
            if(seen && (incoming-last==0 || incoming-last>0x7fffffff))continue;
            last=incoming;seen=true;
            if(!strcmp(cmd.Name,"abort") || !strcmp(cmd.Name,"deda"))mid=AGS_CMD_MID;
            if(!strcmp(cmd.Name,"tmr") || !strcmp(cmd.Name,"handoff"))mid=LVDC_CMD_MID;
            /* Payload was parsed above; initializing the whole packet erases it. */
            CFE_MSG_Init((CFE_MSG_Message_t *)&cmd,CFE_SB_ValueToMsgId(mid),sizeof(cmd.Header));
            CFE_MSG_SetSize((CFE_MSG_Message_t *)&cmd,sizeof(cmd));
            CFE_MSG_SetFcnCode((CFE_MSG_Message_t *)&cmd,0);
            if(CFE_SB_TransmitMsg((CFE_MSG_Message_t *)&cmd,true)!=CFE_SUCCESS)
                CFE_EVS_SendEvent(40,CFE_EVS_EventType_ERROR,"APOLLO IO command transmit failed");
        }
        status=CFE_SB_ReceiveBuffer(&buf,pipe,10);
        if(status==CFE_SB_TIME_OUT)continue;
        if(status!=CFE_SUCCESS){run=CFE_ES_RunStatus_APP_ERROR;break;}
        if(ApolloLength(buf,sizeof(ApolloTelemetry))) {
            const ApolloTelemetry *p=(const ApolloTelemetry *)buf;const char *json=apollo_json(&p->State);
            size_t len=strlen(json);uint16 crc;
            /* Add backend pause state to the canonical snapshot JSON. */
            packet[0]=0xab;packet[1]=0xcd;packet[2]=1;packet[3]=2;Write32(packet+4,++sequence);
            memcpy(packet+10,json,len-1);
            len=(len-1)+(size_t)snprintf((char *)packet+10+len-1,sizeof(packet)-10-len," ,\"paused\":%u}",(unsigned)p->Paused);
            packet[8]=(unsigned char)(len>>8);packet[9]=(unsigned char)len;crc=apollo_crc(packet+2,len+8);
            packet[len+10]=(unsigned char)(crc>>8);packet[len+11]=(unsigned char)crc;
            if(OS_SocketSendTo(fd,packet,len+12,&destination)<0)
                CFE_EVS_SendEvent(41,CFE_EVS_EventType_ERROR,"APOLLO IO telemetry send failed");
        }
    }
    if(opened)OS_close(fd);
    CFE_ES_ExitApp(run);
}
