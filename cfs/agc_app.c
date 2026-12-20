/* cFS owns this state in one application task. No cross-app global pointers. */
#include "apollo_bus.h"
#include <math.h>
#include <stdio.h>
static ApolloState State;
static CFE_SB_PipeId_t Pipe;
static CFE_ES_CDSHandle_t Cds;
static CFE_TBL_Handle_t Table;
static bool CdsReady;
static uint32 RunStatus, Paused, Generation;
static char PreviousEvent[128];
static int32 ValidateLandmark(void *data) {
    ApolloLandmark *t=data;
    return isfinite(t->X) && isfinite(t->Y) && isfinite(t->Z) && fabs(t->X)<=10000 && fabs(t->Y)<=10000 &&
        t->Z>=-100 && t->Z<=100 && memchr(t->Name,0,sizeof(t->Name)) ? CFE_SUCCESS : -1;
}
static void Save(void) {
    if (CdsReady && CFE_ES_CopyToCDS(Cds,&State)!=CFE_SUCCESS)
        CFE_EVS_SendEvent(11,CFE_EVS_EventType_ERROR,"AGC: CDS checkpoint failed");
}
static void SendSensor(uint32 reset) {
    ApolloSensor p;memset(&p,0,sizeof(p));
    p.Altitude=State.pos[2];p.Velocity=State.vel[2];p.Mass=State.mass;
    p.Generation=Generation;p.Contact=State.contact;p.Reset=reset;p.AbortActive=State.authority==2;
    ApolloSend(&p,sizeof(p),APOLLO_SENSOR_MID);
}
static void Publish(void) {
    ApolloTelemetry p;memset(&p,0,sizeof(p));p.State=State;p.Paused=Paused;
    ApolloSend(&p,sizeof(p),APOLLO_STATE_MID);
    if(strcmp(PreviousEvent,State.event)) {
        CFE_EVS_SendEvent(10,CFE_EVS_EventType_INFORMATION,"%s",State.event);
        memcpy(PreviousEvent,State.event,sizeof(PreviousEvent));
    }
}
static void Command(const ApolloCommand *c) {
    int ok=0;
    if(!strcmp(c->Name,"start")) {
        ok=!State.contact && !State.handoff;
        if(ok && !State.demo.scenario && State.program==0 && State.authority==1)ok=apollo_command(&State,"program",63,0);
        if(ok)Paused=0;
    } else if(!strcmp(c->Name,"pause")) {Paused=1;ok=1;}
    else if(!strcmp(c->Name,"demo_step")) {
        if(Paused && State.demo.scenario && isfinite(c->A) && c->A>=.01 && c->A<=60){
            unsigned i,count=(unsigned)llround(c->A/APOLLO_DT);
            for(i=0;i<count;i++){apollo_tick(&State);}
            ok=1;
        }
    }
    else if(!strcmp(c->Name,"key")) {int was=State.engine;ok=apollo_key(&State,c->Text);if(ok && !was && State.engine)Paused=0;}
    else if(!strcmp(c->Name,"save")) {Save();ok=1;}
    else if(!strcmp(c->Name,"restore")) {
        ApolloState restored;
        if(CdsReady && CFE_ES_RestoreFromCDS(&restored,Cds)==CFE_SUCCESS && apollo_valid(&restored)) {
            State=restored;State.external_ags=1;State.ags_valid=0;State.restarts++;Paused=1;
            ++Generation;SendSensor(1);ok=1;
        }
    } else if(!strcmp(c->Name,"landmark")) {
        ApolloLandmark *p=NULL;
        CFE_Status_t status=CFE_TBL_GetAddress((void **)&p,Table);
        if((status==CFE_SUCCESS || status==CFE_TBL_INFO_UPDATED) && p) {
            if(!State.engine) { State.target[0]=p->X;State.target[1]=p->Y;State.target[2]=p->Z;ok=1; }
            CFE_TBL_ReleaseAddress(Table);
        }
    } else if(strcmp(c->Name,"abort") && strcmp(c->Name,"handoff") && strcmp(c->Name,"tmr") && strcmp(c->Name,"deda")) {
        ok=apollo_command(&State,c->Name,c->A,c->B);
        if(ok && (!strcmp(c->Name,"descent") || !strcmp(c->Name,"reset") || !strcmp(c->Name,"mission"))) {State.external_ags=1;Paused=1;++Generation;SendSensor(1);}
    }
    if(!ok)CFE_EVS_SendEvent(12,CFE_EVS_EventType_ERROR,"AGC rejected command %s",c->Name);
    Publish();
}
void AGC_AppMain(void) {
    CFE_Status_t status;CFE_SB_Buffer_t *buf;CFE_SB_MsgId_t mid;
    ApolloLandmark defaults={0,0,0,"Local landing origin"};
    RunStatus=CFE_ES_RunStatus_APP_RUN;Paused=1;Generation=1;CdsReady=false;apollo_init(&State);State.external_ags=1;
    status=CFE_EVS_Register(NULL,0,CFE_EVS_EventFilter_BINARY);
    if(status==CFE_SUCCESS)status=CFE_SB_CreatePipe(&Pipe,32,"APOLLO_AGC");
    if(status==CFE_SUCCESS)status=ApolloSubscribe(Pipe,APOLLO_CMD_MID);
    if(status==CFE_SUCCESS)status=ApolloSubscribe(Pipe,APOLLO_TICK_MID);
    if(status==CFE_SUCCESS)status=ApolloSubscribe(Pipe,AGS_OUTPUT_MID);
    if(status==CFE_SUCCESS)status=ApolloSubscribe(Pipe,LVDC_OUTPUT_MID);
    if(status==CFE_SUCCESS)status=CFE_TBL_Register(&Table,"Landmark",sizeof(defaults),CFE_TBL_OPT_DEFAULT,ValidateLandmark);
    if(status==CFE_SUCCESS)status=CFE_TBL_Load(Table,CFE_TBL_SRC_ADDRESS,&defaults);
    if(status!=CFE_SUCCESS) {CFE_ES_WriteToSysLog("APOLLO AGC initialization failed: %ld\n",(long)status);RunStatus=CFE_ES_RunStatus_APP_ERROR;}
    status=CFE_ES_RegisterCDS(&Cds,sizeof(State),"ApolloStateV2");
    CdsReady=status==CFE_SUCCESS || status==CFE_ES_CDS_ALREADY_EXISTS;
    if(status==CFE_ES_CDS_ALREADY_EXISTS) {
        ApolloState restored;
        if(CFE_ES_RestoreFromCDS(&restored,Cds)==CFE_SUCCESS && apollo_valid(&restored)) {State=restored;State.external_ags=1;State.ags_valid=0;State.restarts++;}
    }
    Save();
    while(CFE_ES_RunLoop(&RunStatus)) {
        status=CFE_SB_ReceiveBuffer(&buf,Pipe,CFE_SB_PEND_FOREVER);
        if(status!=CFE_SUCCESS){RunStatus=CFE_ES_RunStatus_APP_ERROR;break;}
        if(CFE_MSG_GetMsgId(&buf->Msg,&mid)!=CFE_SUCCESS)continue;
        switch(CFE_SB_MsgIdToValue(mid)) {
        case APOLLO_TICK_MID:
            if(!ApolloLength(buf,sizeof(CFE_MSG_CommandHeader_t)))break;
            if(!Paused)apollo_tick(&State);
            /* Use independent wall ticks while paused to keep telemetry and AGS health alive. */
            { static uint32 ticks=0;++ticks;
              if(ticks%5==0)SendSensor(0);
              if(ticks%20==0){CFE_TBL_Manage(Table);Publish();if(!Paused)Save();}
            }
            if(State.contact || State.ags_mode==2)Paused=1;
            break;
        case APOLLO_CMD_MID:if(ApolloCommandValid(buf))Command((const ApolloCommand *)buf);break;
        case AGS_OUTPUT_MID:
            if(ApolloLength(buf,sizeof(AgsOutput))) {
                const AgsOutput *p=(const AgsOutput *)buf;
                if(p->Generation!=Generation || !isfinite(p->Throttle) || p->Throttle<0 || p->Throttle>100)break;
                if(!State.demo.scenario && p->Active && State.authority!=2 && !State.contact && !State.handoff) {apollo_command(&State,"abort",0,0);Paused=0;}
                State.ags_throttle=p->Throttle;State.ags_valid=p->Valid;State.ags_age=0;
                State.deda_address=p->DedaAddress;State.deda_value=p->DedaValue;
            }break;
        case LVDC_OUTPUT_MID:
            if(ApolloLength(buf,sizeof(LvdcOutput))) {
                const LvdcOutput *p=(const LvdcOutput *)buf;
                memcpy(State.tmr,p->Words,sizeof(State.tmr));State.voted=p->Voted;State.tmr_fault=p->Fault;
                if(p->Handoff && apollo_command(&State,"handoff",0,0)) {memcpy(State.orbit_pos,p->Position,sizeof(State.orbit_pos));memcpy(State.orbit_vel,p->Velocity,sizeof(State.orbit_vel));}
            }break;
        default:break;
        }
    }
    CFE_ES_ExitApp(RunStatus);
}
