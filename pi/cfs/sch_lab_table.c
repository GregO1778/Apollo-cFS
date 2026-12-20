#include "cfe_tbl_filedef.h"
#include "sch_lab_tbl.h"
#include "cfe_sb_api_typedefs.h"
/* 100 Hz base: every 2/5/10/20 ticks -> IMU/AGS/GNC/DSKY. */
SCH_LAB_ScheduleTable_t Schedule = {
    .TickRate=100,
    .Config={{CFE_SB_MSGID_WRAP_VALUE(0x18C8),1,0}}
};
CFE_TBL_FILEDEF(Schedule, SCH_LAB.Schedule, Apollo 100Hz base clock, sch_lab_table.tbl)
