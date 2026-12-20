#include "apollo_bus.h"
#include <math.h>
void LVDC_AppMain(void) {
    CFE_SB_PipeId_t pipe;CFE_SB_Buffer_t *buf;CFE_Status_t status;
    uint32 run=CFE_ES_RunStatus_APP_RUN;LvdcOutput out;
    memset(&out,0,sizeof(out));out.Words[0]=out.Words[1]=out.Words[2]=0xa55a;
    out.Position[0]=6571000;out.Velocity[1]=7788;
    status=CFE_EVS_Register(NULL,0,CFE_EVS_EventFilter_BINARY);
    if(status==CFE_SUCCESS)status=CFE_SB_CreatePipe(&pipe,16,"APOLLO_LVDC");
    if(status==CFE_SUCCESS)status=ApolloSubscribe(pipe,LVDC_CMD_MID);
    if(status!=CFE_SUCCESS)run=CFE_ES_RunStatus_APP_ERROR;
    while(CFE_ES_RunLoop(&run)) {
        status=CFE_SB_ReceiveBuffer(&buf,pipe,CFE_SB_PEND_FOREVER);
        if(status!=CFE_SUCCESS){run=CFE_ES_RunStatus_APP_ERROR;break;}
        if(!ApolloCommandValid(buf))continue;
        {const ApolloCommand *c=(const ApolloCommand *)buf;
         out.Handoff=0;
         if(!strcmp(c->Name,"tmr") && isfinite(c->A) && isfinite(c->B) && c->A>=0 && c->A<=2 && c->A==(int)c->A &&
             c->B>=0 && c->B<=4294967295.0 && c->B==floor(c->B))out.Words[(int)c->A]=(uint32)c->B;
         else if(!strcmp(c->Name,"handoff"))out.Handoff=1;
         else continue;
        }
        out.Voted=lvdc_vote(out.Words[0],out.Words[1],out.Words[2],&out.Fault);
        if(out.Fault)CFE_EVS_SendEvent(30,CFE_EVS_EventType_INFORMATION,"LVDC channel disagreement mask %u",out.Fault);
        ApolloSend(&out,sizeof(out),LVDC_OUTPUT_MID);
    }
    CFE_ES_ExitApp(run);
}
