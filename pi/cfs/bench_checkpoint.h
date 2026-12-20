/* Isolated Linux acceptance harness only. Files supplied by pinned test runner. */
#include <stdlib.h>
extern int flight_state(unsigned char *,int,int);
#if ORIGINAL_AGC || ORIGINAL_AGS
extern int flight_aux(unsigned char *,int,int);
#endif
static int TransferFlight(FILE *stream,int load){
    int n=flight_state(NULL,0,0),aux=0,ok;
#if ORIGINAL_AGC || ORIGINAL_AGS
    aux=flight_aux(NULL,0,0);
#endif
    if(n<=0 || n>2000000 || aux<0 || aux>200000)return -1;
    unsigned char *buf=malloc((size_t)(n+aux));
    if(!buf)return -1;
    ok=!load || fread(buf,1,n+aux,stream)==(size_t)(n+aux);
    if(ok)ok=flight_state(buf,n,load)==n;
#if ORIGINAL_AGC || ORIGINAL_AGS
    if(ok)ok=flight_aux(buf+n,aux,load)==aux;
#endif
    if(ok && !load)ok=fwrite(buf,1,n+aux,stream)==(size_t)(n+aux);
    free(buf);
    if(!ok)return -1;
#define FIELD(x) do{if((load?fread(&(x),sizeof(x),1,stream):fwrite(&(x),sizeof(x),1,stream))!=1)return -1;}while(0)
    FIELD(Paused);FIELD(Fault);FIELD(CommandCount);FIELD(RejectedCommands);
    FIELD(StepSequence);FIELD(LastOperation);FIELD(LastAddress);FIELD(LastValue);
    FIELD(ActiveTicks);FIELD(NavigationAvailable);FIELD(NavigationWord);FIELD(NavigationCycle);
    FIELD(WireAvailable);FIELD(WireAddress);FIELD(WireValue);FIELD(WireCycle);FIELD(WireSequence);FIELD(InputRead);
#if ORIGINAL_AGC
    FIELD(NavigationEnabled);FIELD(WireBatchCount);FIELD(WireBatchEmpty);
    FIELD(WireBatchAddress);FIELD(WireBatchValue);FIELD(WireBatchCycle);FIELD(WireBatchSequence);
#endif
#undef FIELD
    return (!Paused || Fault || (load && (fgetc(stream)!=EOF || ferror(stream))))?-1:0;
}
static int CheckpointFile(const char *path,int load){
    FILE *fp=fopen(path,load?"rb":"wb");
    if(!fp)return -1;
    int status=TransferFlight(fp,load);
    if(fclose(fp))return -1;
    return status;
}
