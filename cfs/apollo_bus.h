#ifndef APOLLO_BUS_H
#define APOLLO_BUS_H
#include "cfe.h"
#include "apollo.h"
#include <string.h>
#define APOLLO_CMD_MID 0x18C0
#define AGS_CMD_MID 0x18C1
#define LVDC_CMD_MID 0x18C2
#define APOLLO_TICK_MID 0x18C8
#define APOLLO_STATE_MID 0x08C0
#define APOLLO_SENSOR_MID 0x08C1
#define AGS_OUTPUT_MID 0x08C2
#define LVDC_OUTPUT_MID 0x08C3
typedef struct {
    CFE_MSG_CommandHeader_t Header;
    char Name[16], Text[16];
    double A, B;
} ApolloCommand;
typedef struct {
    CFE_MSG_TelemetryHeader_t Header;
    ApolloState State;
    uint32 Paused;
} ApolloTelemetry;
typedef struct {
    CFE_MSG_TelemetryHeader_t Header;
    double Altitude, Velocity, Mass;
    uint32 Generation;
    uint32 Contact;
    uint32 Reset;
    uint32 AbortActive;
} ApolloSensor;
typedef struct {
    CFE_MSG_TelemetryHeader_t Header;
    double Throttle, DedaValue;
    uint32 Generation;
    uint16 DedaAddress;
    uint8 Active, Valid;
} AgsOutput;
typedef struct {
    CFE_MSG_TelemetryHeader_t Header;
    double Position[3], Velocity[3];
    uint32 Words[3], Voted;
    uint16 Fault;
    uint8 Handoff, Padding;
} LvdcOutput;
typedef struct { double X, Y, Z; char Name[32]; } ApolloLandmark;

static inline bool ApolloLength(const CFE_SB_Buffer_t *buf, size_t expected) {
    CFE_MSG_Size_t actual=0;
    return CFE_MSG_GetSize(&buf->Msg,&actual)==CFE_SUCCESS && actual==expected;
}
static inline bool ApolloCommandValid(const CFE_SB_Buffer_t *buf) {
    CFE_MSG_FcnCode_t code=0;
    const ApolloCommand *c=(const ApolloCommand *)buf;
    return ApolloLength(buf,sizeof(*c)) && CFE_MSG_GetFcnCode(&buf->Msg,&code)==CFE_SUCCESS && code==0 &&
        memchr(c->Name,0,sizeof(c->Name)) && memchr(c->Text,0,sizeof(c->Text));
}
static inline CFE_Status_t ApolloSubscribe(CFE_SB_PipeId_t pipe, uint32 mid) {
    return CFE_SB_Subscribe(CFE_SB_ValueToMsgId(mid),pipe);
}
static inline void ApolloSend(void *packet, size_t size, uint32 mid) {
    CFE_MSG_Message_t *msg=(CFE_MSG_Message_t *)packet;
    /* Init clears Size bytes. Preserve the already populated telemetry body. */
    CFE_MSG_Init(msg,CFE_SB_ValueToMsgId(mid),sizeof(CFE_MSG_TelemetryHeader_t));
    CFE_MSG_SetSize(msg,size);
    CFE_SB_TimeStampMsg(msg);
    if (CFE_SB_TransmitMsg(msg,true)!=CFE_SUCCESS)
        CFE_EVS_SendEvent(19,CFE_EVS_EventType_ERROR,"APOLLO: SB transmit failed MID 0x%04X",(unsigned)mid);
}
#endif
