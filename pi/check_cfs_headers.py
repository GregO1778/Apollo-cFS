"""Compile adapters against NASA's real headers without linking a cFS runtime.

This is an API and syntax check, NOT a cFS integration or timing test.
Generated configuration selects the supplied default headers, basic CCSDS and simple IDs.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parent

def check(bundle):
    root=Path(bundle).resolve()
    compiler=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
    with tempfile.TemporaryDirectory(prefix='apollo-header-check-') as d:
        out=Path(d);headers=[]
        for base in [root/'cfe/modules',root/'osal/src/os/inc',root/'psp/fsw/inc',root/'apps/sch_lab']:
            headers.extend(base.rglob('*.h'))
        includes=sorted({p.parent for p in headers if not any(v in p.parts for v in ['ut-stubs','ut-coverage','unit-test'])})
        for p in headers:
            if p.name.startswith('default_'):(out/p.name[8:]).write_text('#include "'+p.as_posix()+'"\n')
        (out/'cfe_resourceid_typedef.h').write_text('#include "cfe_resourceid_simple.h"\n')
        (out/'cfe_msg_hdr.h').write_text('#include "default_cfe_msg_hdr_pri.h"\n')
        script=''
        for name in ['osal','psp']:
            config='osconfig' if name=='osal' else 'pspconfig'
            script+=f'include("{root.as_posix()}/{name}/default_config.cmake")\nconfigure_file("{root.as_posix()}/{name}/{config}.h.in" "{out.as_posix()}/{config}.h")\n'
        (out/'config.cmake').write_text(script);subprocess.run(['cmake','-P',str(out/'config.cmake')],check=True)
        args=[compiler,'-std=c99','-Wall','-Wextra','-Werror','-fsyntax-only','-I'+str(out),'-I'+str(ROOT/'core'),'-I'+str(ROOT/'cfs')]+['-I'+str(p) for p in includes]
        for name in ['agc_app.c','ags_app.c','lvdc_app.c','apollo_io.c','original_io.c','landmark_tbl.c','sch_lab_table.c']:
            subprocess.run(args+[str(ROOT/'cfs'/name)],check=True);print('PASS',name)
        for name,kind,num,den in [('LM',1,1024000,12),('CM',1,1024000,12),('AGS',0,1024000,1),('LVDC',0,2048000,168)]:
            definitions=[f'-DORIGINAL_ENTRY=ORIGINAL_{name}_AppMain',f'-DORIGINAL_NAME="ORIG_{name}"',
                '-DORIGINAL_IMAGE="/cf/test-image"','-DORIGINAL_COMMAND=0x18D0','-DORIGINAL_TELEMETRY=0x08D0',
                f'-DORIGINAL_CLOCK_NUM={num}',f'-DORIGINAL_CLOCK_DEN={den}',f'-DORIGINAL_AGC={kind}',f'-DORIGINAL_AGS={int(name=="AGS")}']
            subprocess.run(args+definitions+[str(ROOT/'cfs/original_app.c')],check=True);print('PASS original',name)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bundle');check(p.parse_args().bundle)
