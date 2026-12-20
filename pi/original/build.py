"""Offline rebuild of the original-program bench (GPL-2.0-or-later).

The pinned upstream source and supplied program sources are bundled beside this file.
No downloads or changes to the user's original reference folder are performed.
"""
from pathlib import Path
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

from agc_compat import generate as generate_agc_compat

ROOT=Path(__file__).resolve().parent
VENDOR=ROOT/'vendor'

def build():
    candidates=[os.environ.get('CC'),shutil.which('gcc'),shutil.which('clang')]
    cc=next((x for x in candidates if x and Path(x).is_file()),None)
    if not cc:raise RuntimeError('GCC or Clang is required; set CC to the compiler path')
    binaries=ROOT/'bin';binaries.mkdir(exist_ok=True)
    exts='.exe' if os.name=='nt' else ''
    tools={
        'yaYUL':list((VENDOR/'yaYUL').glob('*.c')),
        'yaLEMAP':[VENDOR/'yaLEMAP/yaLEMAP.c',VENDOR/'yaYUL/SymbolTable.c',VENDOR/'yaYUL/strcmpEBCDIC.c'],
        'binLEMAP':[VENDOR/'yaLEMAP/binLEMAP.c'],
        'oct2bin':[VENDOR/'Tools/oct2bin.c',VENDOR/'Tools/utils.c'],
    }
    for name,files in tools.items():
        subprocess.run([cc,'-O2','-fcommon','-DMAIN_PROGRAM','-DNVER="ApolloFlightLab"',*map(str,files),'-o',str(binaries/(name+exts)),'-lm'],check=True)
    validation={}
    for name in ('Luminary210','Artemis072','FP8'):
        folder=ROOT/'programs'/name;ags=name=='FP8'
        with (folder/'assembly.log').open('wb') as log:
            subprocess.run([str(binaries/(('yaLEMAP' if ags else 'yaYUL')+exts)), 'FP8.aea' if ags else 'MAIN.agc'],cwd=folder,stdout=log,stderr=subprocess.STDOUT,check=True)
        with (folder/(name+'.binsource')).open('rb') as inp,(folder/'binary-check.log').open('wb') as log:
            subprocess.run([str(binaries/(('binLEMAP' if ags else 'oct2bin')+exts))],cwd=folder,stdin=inp,stdout=log,stderr=subprocess.STDOUT,check=True)
        assembled=folder/('yaLEMAP.bin' if ags else 'MAIN.agc.bin')
        reference=folder/('binLEMAP.bin' if ags else 'oct2bin.bin')
        data=assembled.read_bytes()
        if data!=reference.read_bytes():raise RuntimeError(f'{name} does not match its archived binary')
        (folder/(name+'.bin')).write_bytes(data)
        validation[name]={'binary_match':True,'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest()}
    (ROOT/'assembly-validation.json').write_text(json.dumps(validation,indent=2))
    agc_compat_source=generate_agc_compat(ROOT)
    engines={'agc':['yaAGC/agc_engine.c','yaAGC/agc_engine_init.c'],
             'ags':['yaAGS/aea_engine.c','yaAGS/aea_engine_init.c'],
             }
    for name,files in engines.items():
        flags=['-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC']
        includes=['-I'+str(VENDOR/d) for d in ('yaAGC','yaAGS')]
        output=binaries/(name+'-electrical'+('.dll' if os.name=='nt' else '.so'))
        subprocess.run([cc,*flags,*includes,str(ROOT/(name+'_host.c')),*[str(agc_compat_source if f=='yaAGC/agc_engine.c' else VENDOR/f) for f in files],'-o',str(output),'-lm'],check=True)
    print('Original engines rebuilt; AGC/AGS binary matches verified.')

if __name__=='__main__':build()
