"""Original FP8 display output encodings under isolated synthetic inputs."""
import ctypes,hashlib,os,shutil,subprocess,tempfile,unittest
from pathlib import Path

class OriginalDisplayEncodingTests(unittest.TestCase):
 def test_original_altitude_rate_and_lateral_display_encodings(self):
  root=Path(__file__).resolve().parents[1]/'original';v=root/'vendor';image=root/'programs/FP8/FP8.bin'
  self.assertEqual(hashlib.sha256(image.read_bytes()).hexdigest(),'ff441d4d4e5c20ab5b3d50a7ee5fe86576563496babe288530880afb235e1806')
  with tempfile.TemporaryDirectory() as temp:
   folder=Path(temp);source=folder/'fixture.c';source.write_text('''#include "ags_host.c"
unsigned display_fixture(int mode,int input){
 cpu.ProgramCounter=mode==0?06346:mode==1?06330:03367;
 cpu.Memory[mode==0?0214:mode==1?0444:0270]=input&0777777;
 cpu.Accumulator=cpu.Quotient=cpu.Index=cpu.Overflow=cpu.Halt=0;
 cpu.CycleCounter=0;cpu.Next20msSignal=20480;
 for(int i=0;i<30;i++){
  if(cpu_step(1))return ~0u;
  if(cpu.ProgramCounter==(mode==0?06356:mode==1?06344:06346))
   return cpu.OutputPorts[mode==2?IO_6020:IO_6010];
 }
 return ~1u;
}
''')
   cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
   if not cc:raise RuntimeError('C compiler required for original routine qualification')
   binary=folder/('fixture.dll' if os.name=='nt' else 'fixture.so')
   built=subprocess.run([cc,'-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC','-I'+str(root),'-I'+str(v/'yaAGS'),'-I'+str(v/'yaAGC'),str(source),str(v/'yaAGS/aea_engine.c'),str(v/'yaAGS/aea_engine_init.c'),'-o',str(binary),'-lm'],capture_output=True,text=True)
   self.assertEqual(built.returncode,0,built.stderr);lib=ctypes.CDLL(str(binary))
   try:
    lib.cpu_load.argtypes=[ctypes.c_char_p];self.assertEqual(lib.cpu_load(str(image).encode()),0)
    lib.cpu_memory.argtypes=[ctypes.c_int,ctypes.c_int]
    self.assertEqual(lib.cpu_memory(0,0o213)*64,76864)
    self.assertEqual(lib.cpu_memory(0,0o271)/16,200)
    fn=lib.display_fixture;fn.argtypes=[ctypes.c_int,ctypes.c_int];fn.restype=ctypes.c_uint
    for raw in range(-131071,131072):
     self.assertEqual(fn(0,raw),(2*max(0,raw))&0o777770,('altitude',raw))
     self.assertEqual(fn(1,raw),((0o400000 if raw>=0 else 0)|abs(raw))&0o777770,('rate',raw))
    for raw in range(-131071,131072,31):
     actual=fn(2,raw);self.assertEqual(actual&511,0)
     self.assertEqual(bool(actual&0o400000),raw<0,raw)
     magnitude=actual&0o377777
     # DVP and output register truncate at most one 9-bit adapter quantum.
     expected=min(abs(raw)/16,200)
     self.assertLessEqual(abs(magnitude*200/131072-expected),200/256,raw)
   finally:
    if os.name=='nt':
     import _ctypes
     _ctypes.FreeLibrary(lib._handle)

if __name__=='__main__':unittest.main()
