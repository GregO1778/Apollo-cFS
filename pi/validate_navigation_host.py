"""Compile the navigation capture test against the pinned original AGC engine."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parent
def validate():
    cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
    vendor=ROOT/'original/vendor/yaAGC'
    with tempfile.TemporaryDirectory() as temp:
        binary=Path(temp)/('navigation-test.exe' if os.name=='nt' else 'navigation-test')
        subprocess.run([cc,'-std=gnu99','-O2','-fcommon','-I'+str(vendor),str(ROOT/'tests/navigation_host_test.c'),str(vendor/'agc_engine.c'),str(vendor/'agc_engine_init.c'),'-o',str(binary),'-lm'],check=True)
        subprocess.run([str(binary)],check=True)
if __name__=='__main__':validate()
