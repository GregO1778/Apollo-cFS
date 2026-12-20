"""Generate compile-time, same-ABI simulation state accessors in a disposable source copy."""
from pathlib import Path
import subprocess

HOST={
'agc':'cpu core_lost outputs writes cdu_zero_assertions cdu_zero_cycle throttle_phase throttle_positive throttle_negative throttle_zero nav_enabled nav_fault nav_pending nav_word nav_head nav_count nav_words nav_cycles radar_words radar_ready radar_requests radar_misses radar_last_select rr_error rr_zero_count',
'ags':'cpu telemetry_output_events core_lost nav_receipts nav_ready nav_words nav_received_cycle nav_consumed_cycle core_boot_image writes deda deda_count visits DedaBuffer DedaBufferCount DedaBufferWanted DedaBufferReadout DedaBufferDefault',
'lvdc':'state selector resolverMux resolverICR counterTest cycleCount instructions writes failure interruptSources interruptLimited interruptLinesEnabled sampleCycle sampleCount sampleWord telemetryMode instructionFromDataMemory dataFromInstructionMemory dataOverwritesInstructionMemory'}
SOURCES={'agc':['agc_engine_compat.c','vendor/yaAGC/agc_engine_init.c'],
'ags':['vendor/yaAGS/aea_engine.c','vendor/yaAGS/aea_engine_init.c'],
'lvdc':['vendor/yaLVDC/runOneInstruction.c','vendor/yaLVDC/readAssemblies.c','vendor/yaLVDC/processInterruptsAndIO.c']}
EXTRA={'agc':('static int CountCDUX = 0, CountCDUY = 0, CountCDUZ = 0;', 'CduFifos CduChecker CountCDUX CountCDUY CountCDUZ ImuCduCount ImuChannel14'),
'ags':('static int Count = 0;', 'Count')}


def accessor(name,fields,guard=''):
    s='\n#include <string.h>\nint '+name+'(unsigned char *p,int size,int load){int n=0;\n'+guard
    for v in fields.split():
        s+=f'if(p && size-n<(int)sizeof({v}))return -1; if(p){{if(load)memcpy(&{v},p+n,sizeof({v}));else memcpy(p+n,&{v},sizeof({v}));}} n+=sizeof({v});\n'
    return s+'return n;}\n'


def build(root):
    root=Path(root).resolve()
    if root!=Path.cwd()/'scratch':raise ValueError('Build in an isolated scratch copy')
    for kind,files in SOURCES.items():
        host=root/(kind+'_host.c')
        fields=HOST[kind]+' wire_events wire_head wire_count wire_sequence wire_enabled wire_fault'
        guard=''
        if kind in EXTRA:
            ptr='cpu.'+kind+'_clientdata'
            guard='if('+ptr+')return -1; if(load && p){ void *client; if(size<(int)sizeof(cpu))return -1;memcpy(&client,p+((unsigned char*)&'+ptr+'-(unsigned char*)&cpu),sizeof(client));if(client)return -1;}\n'
            source=root/files[0]
            decl,extra=EXTRA[kind]
            s=source.read_text()
            assert s.count(decl)==1
            source.write_text(decl+'\n'+s.replace(decl,'')+accessor('flight_aux',extra))
        host.write_text(host.read_text()+accessor('flight_state',fields,guard))
        subprocess.run(['gcc','-O2','-fcommon','-shared','-fPIC','-Wl,--build-id=none',*['-Ivendor/'+d for d in ('yaAGC','yaAGS','yaLVDC')],host.name,*files,'-o',kind+'.so','-lm'],cwd=root,check=True)
