/* Original-engine cFS integration, GPL-2.0-or-later. */
#ifndef ORIGINAL_BUS_H
#define ORIGINAL_BUS_H
#include "cfe.h"
#include <stdint.h>
#define ORIGINAL_TICK_MID 0x18D8
/* Four command IDs 18D0..18D3, telemetry IDs 08D0..08D3. */
typedef struct {
    CFE_MSG_CommandHeader_t Header;
    uint32 Operation; /* 0 pause, 1 resume, 2 input, 3 pulse, 4 AGS, 5 radar,
                        6 step, 7 PIPA batch, 8 navigation enable, 9 pop, 10 DEDA, 11 CM optical pulses, 12 wire enable, 13 wire pop, 14 input bit, 15 input read, 16 DEDA read, 17 DEDA signed digits, 19 LVDC selector enable, 20 selector pop, 21 LM radar resolver pulses, 22 read AGC erasable word (InputRead result) */
    int32 Address, Value;
} OriginalCommand;
typedef struct {
    CFE_MSG_TelemetryHeader_t Header;
    uint64 Cycles, SchedulerTicks;
    uint32 Paused, Fault;
    uint32 CommandCount, RejectedCommands, StepSequence, LastOperation;
    int32 LastAddress, LastValue;
    uint64 NavigationCycle;
    uint32 NavigationAvailable, NavigationWord;
    uint64 WireCycle, WireSequence;
    uint32 WireAvailable, WireAddress, WireValue;
    int32 InputRead;
    char State[4096]; /* NUL-terminated state, including throttle + navigation */
} OriginalTelemetry;
#endif
