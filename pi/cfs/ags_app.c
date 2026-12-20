#include "apollo_bus.h"
#include <stdio.h>
void AGS_AppMain(void) {
    CFE_SB_PipeId_t pipe;CFE_SB_Buffer_t *buf;CFE_SB_MsgId_t mid;CFE_Status_t status;
    uint32 run=CFE_ES_RunStatus_APP_RUN;ApolloSensor sensor;AgsOutput out;
    memset(&sensor,0,sizeof(sensor));memset(&out,0,sizeof(out));
    status=CFE_EVS_Register(NULL,0,CFE_EVS_EventFilter_BINARY);
    if(status==CFE_SUCCESS)status=CFE_SB_CreatePipe(&pipe,32,"APOLLO_AGS");
    if(status==CFE_SUCCESS)status=ApolloSubscribe(pipe,AGS_CMD_MID);
    if(status==CFE_SUCCESS)status=ApolloSubscribe(pipe,APOLLO_SENSOR_MID);
    if(status!=CFE_SUCCESS)run=CFE_ES_RunStatus_APP_ERROR;
    while(CFE_ES_RunLoop(&run)) {
        status=CFE_SB_ReceiveBuffer(&buf,pipe,500);
        if(status==CFE_SB_TIME_OUT){out.Valid=0;out.Throttle=0;ApolloSend(&out,sizeof(out),AGS_OUTPUT_MID);continue;}
        if(status!=CFE_SUCCESS){run=CFE_ES_RunStatus_APP_ERROR;break;}
        if(CFE_MSG_GetMsgId(&buf->Msg,&mid)!=CFE_SUCCESS)continue;
        if(CFE_SB_MsgIdToValue(mid)==APOLLO_SENSOR_MID && ApolloLength(buf,sizeof(sensor))) {
            memcpy(&sensor,buf,sizeof(sensor));
            if(sensor.Reset || sensor.Generation!=out.Generation){out.Active=(uint8)sensor.AbortActive;out.Generation=sensor.Generation;}
            out.Valid=1;
            out.Throttle=ags_guidance(out.Active && !sensor.Contact,sensor.Altitude,sensor.Velocity,sensor.Mass);
            ApolloSend(&out,sizeof(out),AGS_OUTPUT_MID);
        } else if(CFE_SB_MsgIdToValue(mid)==AGS_CMD_MID && ApolloCommandValid(buf)) {
            const ApolloCommand *c=(const ApolloCommand *)buf;
            if(!strcmp(c->Name,"abort") && out.Valid && !sensor.Contact) {
                out.Active=1;out.Throttle=100;
                CFE_EVS_SendEvent(20,CFE_EVS_EventType_INFORMATION,"AGS abort authority requested");
            } else if(!strcmp(c->Name,"deda")) {
                char address[4];
                if(c->A<0 || c->A>511 || c->A!=(int)c->A)continue;
                snprintf(address,sizeof(address),"%03o",(unsigned)c->A);
                if(!ags_parse(address,c->Text,&out.DedaAddress,&out.DedaValue)) {
                    CFE_EVS_SendEvent(21,CFE_EVS_EventType_ERROR,"AGS invalid DEDA entry");continue;
                }
            } else continue;
            ApolloSend(&out,sizeof(out),AGS_OUTPUT_MID);
        }
    }
    CFE_ES_ExitApp(run);
}
