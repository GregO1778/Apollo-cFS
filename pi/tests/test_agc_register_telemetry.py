"""Exhaustively exercise the real C telemetry producer in an isolated fixture."""
import json,os,shutil,subprocess,sys,tempfile,unittest
from pathlib import Path
class RegisterTelemetryTests(unittest.TestCase):
 def test_all_sixteen_bit_patterns_preserve_register_width(self):
  root=Path(__file__).resolve().parents[1]/'original';vendor=root/'vendor';cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
  self.assertTrue(cc and Path(cc).is_file(),'C compiler required for telemetry producer qualification')
  with tempfile.TemporaryDirectory(prefix='apollo-register-width-') as directory:
   folder=Path(directory);fixture=folder/'formatter.c';library=folder/('formatter.dll' if os.name=='nt' else 'formatter.so')
   fixture.write_text('#include "agc_host.c"\nconst char *format_register_fixture(unsigned value){const unsigned regs[]={RegZ,RegA,RegL,RegQ,RegEB,RegFB};for(unsigned i=0;i<6;i++)cpu.Erasable[0][regs[i]]=(int16_t)value;return cpu_status();}\n')
   built=subprocess.run([cc,'-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC','-I'+str(root),'-I'+str(vendor/'yaAGC'),str(fixture),str(root/'agc_engine_compat.c'),str(vendor/'yaAGC/agc_engine_init.c'),'-o',str(library),'-lm'],capture_output=True,text=True)
   self.assertEqual(built.returncode,0,built.stderr)
   check='''import ctypes,json,sys
lib=ctypes.CDLL(sys.argv[1]);lib.format_register_fixture.argtypes=[ctypes.c_uint];lib.format_register_fixture.restype=ctypes.c_char_p
for word in range(65536):
 s=json.loads(lib.format_register_fixture(word))
 if any(s[k]!=word for k in ('pc','a','l','q','eb','fb')):raise AssertionError((word,s))
print(json.dumps(dict(passed=True,checks=65536*6)))
'''
   result=subprocess.run([sys.executable,'-B','-c',check,str(library)],capture_output=True,text=True)
   self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(json.loads(result.stdout),dict(passed=True,checks=393216))
if __name__=='__main__':unittest.main()
