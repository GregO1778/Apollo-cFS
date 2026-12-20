"""Build the portable C guidance library with an installed compiler."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile
import uuid

ROOT = Path(__file__).resolve().parent

def build():
    candidates = [os.environ.get('CC'), shutil.which('gcc'), shutil.which('clang')]
    compiler = next((c for c in candidates if c and Path(c).is_file()), None)
    if not compiler:
        raise RuntimeError('Install GCC or Clang, or set CC to your C compiler.')
    dest = ROOT / 'bin'
    dest.mkdir(exist_ok=True)
    output = dest / ('apollo.dll' if os.name == 'nt' else 'libapollo.so')
    flags = ['-std=c99', '-O2', '-Wall', '-Wextra', '-Werror', '-shared']
    if os.name != 'nt':
        flags += ['-fPIC']
    else:
        flags += ['-static-libgcc']
    # Link locally: MinGW cannot reliably create DLLs at a UNC destination.
    # Preserve an existing usable library if compilation or copying fails.
    with tempfile.TemporaryDirectory(prefix='apollo-build-') as directory:
        candidate=Path(directory)/output.name
        subprocess.run([compiler, *flags, str(ROOT/'core/apollo.c'), '-o', str(candidate), '-lm'], check=True)
        subprocess.run([sys.executable,'-c','import ctypes,sys;ctypes.CDLL(sys.argv[1])',str(candidate)],check=True)
        staged=output.with_name(output.name+'.'+uuid.uuid4().hex+'.new')
        try:
            shutil.copy2(candidate,staged)
            staged.replace(output)
        finally:
            if staged.exists():staged.unlink()
    print('Built', output)
    return output

if __name__ == '__main__':
    build()
