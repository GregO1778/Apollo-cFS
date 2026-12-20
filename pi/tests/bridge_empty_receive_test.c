/* Execute the production bridge against controlled software-bus outcomes. */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#define ORIGINAL_BUS_H
#define CFE_ES_BAD_ARGUMENT -7
#define CFE_SUCCESS 0
#define OS_SUCCESS 0
#define CFE_SB_TIME_OUT 1
#define CFE_SB_NO_MESSAGE 2
#define CFE_ES_RunStatus_APP_RUN 1
#define CFE_ES_RunStatus_APP_ERROR 3
#define CFE_EVS_EventFilter_BINARY 0
#define CFE_EVS_EventType_ERROR 1
#define OS_SocketDomain_INET 0
#define OS_SocketType_DATAGRAM 0
typedef int32_t int32; typedef int64_t int64; typedef uint32_t uint32; typedef uint64_t uint64;
typedef int CFE_ES_AppId_t; typedef int CFE_Status_t; typedef int CFE_SB_PipeId_t; typedef int osal_id_t; typedef int OS_SockAddr_t;
typedef int CFE_MSG_Message_t; typedef unsigned CFE_SB_MsgId_t; typedef size_t CFE_MSG_Size_t;
typedef struct {int Header;uint32 Operation;int32 Address,Value;} OriginalCommand;
typedef struct {int Header;uint64 Cycles,SchedulerTicks;uint32 Paused,Fault,CommandCount,RejectedCommands,StepSequence,LastOperation;int32 LastAddress,LastValue;uint64 NavigationCycle;uint32 NavigationAvailable,NavigationWord;uint64 WireCycle,WireSequence;uint32 WireAvailable,WireAddress,WireValue;int32 InputRead;char State[2048];} OriginalTelemetry;
typedef struct {int Msg;} CFE_SB_Buffer_t;
static int receives,sends,errors,closed,exited,mode,packet_sent,restarts,acks;
static OriginalTelemetry telemetry;
static int CFE_EVS_Register(void*a,int b,int c){return 0;}
static int CFE_SB_CreatePipe(int*a,int b,const char*c){*a=1;return 0;}
static unsigned CFE_SB_ValueToMsgId(unsigned n){return n;}
static unsigned CFE_SB_MsgIdToValue(unsigned n){return n;}
static int CFE_SB_Subscribe(unsigned a,int b){return 0;}
static int OS_SocketOpen(int*a,int b,int c){*a=1;return 0;}
static int OS_SocketAddrInit(int*a,int b){*a=0;return 0;}
static int OS_SocketAddrFromString(int*a,const char*b){return 0;}
static int OS_SocketAddrSetPort(int*a,int b){return 0;}
static int OS_SocketBind(int a,int*b){return 0;}
static int CFE_ES_RunLoop(uint32*a){return *a==1;}
static int CFE_ES_GetAppIDByName(int *id,const char *name){assert(!strcmp(name,"ORIG_CM"));*id=42;return 0;}
static int CFE_ES_RestartApp(int id){assert(id==42);restarts++;return 0;}
static int OS_SocketRecvFrom(int a,void*b,size_t c,int*d,int e){
 if(mode && !packet_sent){
  unsigned char *p=b;memset(p,0,16);memcpy(p,"APO2",4);p[4]=1;p[5]=18;
  if(mode==2)p[15]=1;
  packet_sent=1;return 16;
 }
 return -1;
}
static int CFE_MSG_Init(int*a,unsigned b,size_t c){return 0;}
static int CFE_MSG_SetFcnCode(int*a,int b){return 0;}
static int CFE_SB_TransmitMsg(int*a,bool b){return 0;}
static int OS_SocketSendTo(int a,const void*b,size_t c,int*d){
 if(strstr(b,"restart_requested")){
  acks++;assert(strstr(b,mode==1?"true":"false"));
 }else{sends++;assert(strstr(b,"\"computer\":\"LM\""));}
 return c;
}
static int CFE_SB_ReceiveBuffer(CFE_SB_Buffer_t**b,int p,int t){
 assert(t==1);receives++;
 if(receives==1)return CFE_SB_NO_MESSAGE;
 if(receives==2)return CFE_SB_TIME_OUT;
 if(receives==3){*b=(CFE_SB_Buffer_t*)&telemetry;return CFE_SUCCESS;}
 return -99;
}
static int CFE_EVS_SendEvent(int a,int b,const char*c,...){errors++;return 0;}
static int CFE_ES_WriteToSysLog(const char*a,...){return 0;}
static int CFE_MSG_GetMsgId(int*a,unsigned*b){*b=0x08D0;return 0;}
static int CFE_MSG_GetSize(int*a,size_t*b){*b=sizeof(telemetry);return 0;}
static int OS_close(int a){closed++;return 0;}
static void CFE_ES_ExitApp(uint32 a){assert(a==3);exited++;}
#include "../cfs/original_io.c"
int main(void){
 strcpy(telemetry.State,"{}");
 for(mode=0;mode<3;mode++){
  receives=sends=errors=closed=exited=packet_sent=restarts=acks=0;
  ORIGINAL_IO_AppMain();
  assert(receives==4 && sends==1 && errors==1 && closed==1 && exited==1);
  assert(restarts==(mode==1));assert(acks==(mode!=0));
 }
 puts("PASS: both empty statuses survive; real receive error stops bridge; restart acceptance and rejection verified");
 return 0;
}
