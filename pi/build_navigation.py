"""Build the navigation-capable AGC library without replacing a running library."""
import os
from pathlib import Path
import shutil
import subprocess
from original.agc_compat import generate as generate_agc_compat

def build():
    root=Path(__file__).resolve().parent/'original'
    vendor=root/'vendor/yaAGC'
    cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
    output=root/'bin'/('agc-electrical'+('.dll' if os.name=='nt' else '.so'))
    compatible=generate_agc_compat(root)
    subprocess.run([cc,'-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC',
        '-I'+str(vendor),str(root/'agc_host.c'),str(compatible),
        str(vendor/'agc_engine_init.c'),'-o',str(output),'-lm'],check=True)
    print('Navigation engine ready:',output)
if __name__=='__main__':build()
