"""Execute original Luminary/FP8 with their PGNS downlink connected.

Builds isolated libraries so an open UI's engines are not replaced.
This exercises the electrical path, not a complete mission initialization.
"""
import argparse
import ctypes
from fractions import Fraction
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from navigation_link import NavigationLink

ROOT=Path(__file__).resolve().parent

def run(seconds, enable_receiver=False):
    if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 1<=seconds<=60:
        raise ValueError('Use a duration from 1 to 60 seconds')
    cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
    vendor=ROOT/'original/vendor';link=NavigationLink();trace=[]
    with tempfile.TemporaryDirectory() as temp:
        libs={}
        for kind,folder,source,image in (
            ('agc','yaAGC','agc','Luminary210/Luminary210.bin'),
            ('ags','yaAGS','aea','FP8/FP8.bin')):
            path=Path(temp)/(kind+('.dll' if os.name=='nt' else '.so'))
            subprocess.run([cc,'-O2','-fcommon','-shared',
                '-static-libgcc' if os.name=='nt' else '-fPIC',
                '-I'+str(vendor/folder),str(ROOT/'original'/(kind+'_host.c')),
                str(vendor/folder/(source+'_engine.c')),str(vendor/folder/(source+'_engine_init.c')),
                '-o',str(path),'-lm'],check=True)
            lib=ctypes.CDLL(str(path));libs[kind]=lib
            lib.cpu_load.argtypes=[ctypes.c_char_p]
            lib.cpu_status.restype=ctypes.c_char_p
            lib.cpu_cycles.restype=ctypes.c_ulonglong
            if lib.cpu_load(str(ROOT/'original/programs'/image).encode()):raise ValueError('Image load failed')
        agc,ags=libs['agc'],libs['ags']
        ags.cpu_deda.argtypes=[ctypes.c_char_p]
        agc.cpu_navigation_pop.argtypes=[ctypes.POINTER(ctypes.c_uint),ctypes.POINTER(ctypes.c_ulonglong)]
        agc.cpu_navigation_enable(1)
        try:
            for tick in range(1,math.ceil(seconds*1000)+1):
                # The same CLR and buffered digit sequence used by the DEDA UI.
                # Address 414 is FP8 S14 (navigation initialize), not a memory poke.
                if enable_receiver:
                    if tick==2000:ags.cpu_input(5,0o757777)
                    if tick==3100:ags.cpu_input(5,0o777777)
                    if tick==4200 and ags.cpu_deda(b'414010000'):raise ValueError('DEDA rejected receive request')
                now=Fraction(tick,1000)
                for lib,hz in ((agc,Fraction(1024000,12)),(ags,Fraction(1024000))):
                    count=math.ceil(now*hz)-lib.cpu_cycles()
                    if count>0 and lib.cpu_step(count)<0:raise ValueError('Engine step failed')
                word=ctypes.c_uint();cycle=ctypes.c_ulonglong()
                while True:
                    result=agc.cpu_navigation_pop(ctypes.byref(word),ctypes.byref(cycle))
                    if result<0:raise ValueError('AGC navigation capture overflow')
                    if not result:break
                    link.transmit(word.value,cycle.value)
                trace.extend(link.deliver(now,lambda value:ags.cpu_port_packet(0o17,value)))
            report={'completed':True,'full_navigation_initialization_validated':False,
                'full_mission_validated':False,'seconds':float(now),'link':link.snapshot(),'trace':trace,
                'computers':{name:json.loads(lib.cpu_status()) for name,lib in libs.items()},
                'receiver':{'deda_receive_requested':enable_receiver,'s14':ags.cpu_memory(0,0o414),
                    'initialize_flag':ags.cpu_memory(0,0o563),'received_word_count':ags.cpu_memory(0,0o562),
                    'pgns_routine_visits':ags.cpu_visits(0o7420)},
                'timing':'20 ms serial interval from AGC pair completion; receiver delivery quantized to 1 ms',
                'limitations':['CDU angle transfer not connected','Flight loads and alignment not applied',
                    'No DSKY navigation-list selection performed; complete navigation list transfer not established'],
                'host_sha256':{kind:hashlib.sha256((ROOT/'original'/(kind+'_host.c')).read_bytes()).hexdigest() for kind in libs}}
        finally:
            # Explicitly release temporary DLLs on Windows before directory cleanup.
            if os.name=='nt':
                import _ctypes
                for lib in libs.values():_ctypes.FreeLibrary(lib._handle)
        return report

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=5)
    parser.add_argument('--enable-receiver',action='store_true',help='Enter DEDA 414 +10000 through original FP8 console processing')
    parser.add_argument('--output',type=Path,default=ROOT/'validation/navigation-link.json')
    args=parser.parse_args();report=run(args.seconds,args.enable_receiver)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['link']))

if __name__=='__main__':main()
