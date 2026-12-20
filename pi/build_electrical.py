"""Rebuild electrical adapters into separate libraries, without downloads."""
from pathlib import Path
import os,shutil,subprocess,tempfile,uuid
from original.agc_compat import generate as generate_agc_compat
ROOT=Path(__file__).resolve().parent/'original'
def build():
 cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
 agc_compat_source=generate_agc_compat(ROOT)
 engines={'agc':['yaAGC/agc_engine.c','yaAGC/agc_engine_init.c'],'ags':['yaAGS/aea_engine.c','yaAGS/aea_engine_init.c'],'lvdc':['yaLVDC/runOneInstruction.c','yaLVDC/readAssemblies.c','yaLVDC/processInterruptsAndIO.c']}
 for kind,files in engines.items():
  output=ROOT/'bin'/(kind+'-electrical'+('.dll' if os.name=='nt' else '.so'))
  output.parent.mkdir(parents=True,exist_ok=True)
  # Link locally, then replace only a successfully built library. Some Windows
  # linkers unlink an existing DLL before failing to write a UNC output path.
  with tempfile.TemporaryDirectory(prefix='apollo-electrical-') as directory:
   candidate=Path(directory)/output.name
   subprocess.run([cc,'-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC',*['-I'+str(ROOT/'vendor'/d) for d in ('yaAGC','yaAGS','yaLVDC')],str(ROOT/(kind+'_host.c')),*[str(agc_compat_source if f=='yaAGC/agc_engine.c' else ROOT/'vendor'/f) for f in files],'-o',str(candidate),'-lm'],check=True)
   staged=output.with_name(output.name+'.'+uuid.uuid4().hex+'.new')
   try:
    shutil.copy2(candidate,staged);staged.replace(output)
   finally:
    if staged.exists():staged.unlink()

 print('Electrical libraries built')
if __name__=='__main__':build()
