/* Ordered adapter output capture. GPL-2.0-or-later. */
#ifndef APOLLO_ELECTRICAL_EVENTS_H
#define APOLLO_ELECTRICAL_EVENTS_H
#define WIRE_CAPACITY 4096
static struct { unsigned address,value; unsigned long long cycle,sequence; } wire_events[WIRE_CAPACITY];
static unsigned wire_head,wire_count;
static unsigned long long wire_sequence;
static int wire_enabled,wire_fault;
static void wire_reset(void){wire_head=wire_count=0;wire_sequence=0;wire_enabled=wire_fault=0;}
int cpu_wire_enable(int enabled){
    if(enabled!=1 || wire_enabled || wire_fault)return -1;
    wire_enabled=1;return 0;
}
static void wire_capture(unsigned address,unsigned value,unsigned long long cycle){
    if(!wire_enabled || wire_fault)return;
    if(wire_count==WIRE_CAPACITY){wire_fault=1;return;}
    unsigned i=(wire_head+wire_count)%WIRE_CAPACITY;
    wire_events[i].address=address;wire_events[i].value=value;
    wire_events[i].cycle=cycle;wire_events[i].sequence=++wire_sequence;wire_count++;
}
int cpu_wire_pop(unsigned *address,unsigned *value,unsigned long long *cycle,unsigned long long *sequence){
    if(wire_fault)return -1;
    if(!wire_count)return 0;
    *address=wire_events[wire_head].address;*value=wire_events[wire_head].value;
    *cycle=wire_events[wire_head].cycle;*sequence=wire_events[wire_head].sequence;
    wire_head=(wire_head+1)%WIRE_CAPACITY;wire_count--;return 1;
}
#endif
