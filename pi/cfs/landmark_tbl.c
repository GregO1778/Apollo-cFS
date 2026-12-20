#include "apollo_bus.h"
#include "cfe_tbl_filedef.h"
ApolloLandmark Landmark = {0,0,0,"Local landing origin"};
CFE_TBL_FILEDEF(Landmark, AGC.Landmark, Apollo local landing target, apollo_landmark.tbl)
