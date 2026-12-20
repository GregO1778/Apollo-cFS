"""Compile and test the real radar callback without replacing running libraries."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent

def validate():
    cc = os.environ.get('CC') or (__import__('shutil').which('gcc')
        if Path(__import__('shutil').which('gcc')).is_file() else shutil.which('gcc'))
    if not cc:
        raise RuntimeError('Set CC to GCC or Clang')
    vendor = ROOT/'original/vendor/yaAGC'
    with tempfile.TemporaryDirectory() as temp:
        binary = Path(temp)/('radar-test.exe' if os.name == 'nt' else 'radar-test')
        subprocess.run([cc, '-std=gnu99', '-O2', '-fcommon', '-I'+str(vendor),
                        str(ROOT/'tests/radar_host_test.c'),
                        str(vendor/'agc_engine.c'), str(vendor/'agc_engine_init.c'),
                        '-o', str(binary), '-lm'], check=True)
        subprocess.run([str(binary)], check=True)

if __name__ == '__main__':
    validate()
