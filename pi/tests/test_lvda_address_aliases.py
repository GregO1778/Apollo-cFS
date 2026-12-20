"""PIO source-selection bits must not change the physical LVDA destination."""
import ctypes,os,shutil,subprocess,tempfile,unittest
from pathlib import Path
from lvda_attitude_commands import AttitudeCommands,decode
class LvdaAddressAliasTests(unittest.TestCase):
 HOST_ROOT=None
 def test_all_ladder_codes_and_source_aliases_reach_same_axis(self):
  for port,axis in ((0o146,'pitch'),(0o152,'roll'),(0o156,'yaw')):
   for source in (0,0o200,0o400,0o600):
    c=AttitudeCommands()
    for word in range(512):
     result=c.consume(dict(sequence=word+1,cycle=word,address=port|source,value=word));self.assertEqual(result,axis);self.assertEqual(c.channels[axis]['radians'],decode(word))
 def test_clamp_aliases_retain_post_clamp_rejection(self):
  for source in (0,0o200,0o400,0o600):
   c=AttitudeCommands();self.assertEqual(c.consume(dict(sequence=1,cycle=1,address=0o172|source,value=12345)),'clamp');self.assertTrue(c.clamped)
   with self.assertRaisesRegex(ValueError,'after PIO172 clamp'):c.consume(dict(sequence=2,cycle=2,address=0o152|source,value=1))
 def test_host_icr_set_reset_preserves_all_26_bits_for_each_source_alias(self):
  root=Path(__file__).resolve().parents[1]/'original';host=self.HOST_ROOT or root;vendor=root/'vendor'
  with tempfile.TemporaryDirectory() as temp:
   path=Path(temp);source=path/'fixture.c';source.write_text('''#include "lvdc_host.c"
unsigned alias_icr_fixture(unsigned address,unsigned initial,unsigned word){
 resolverICR=initial;state.pioChange=address&0177;state.pioChangeFull=address;
 state.pio[state.pioChange]=word;captureOutput();return resolverICR;
}
''')
   cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'));self.assertTrue(cc)
   binary=path/('fixture.dll' if os.name=='nt' else 'fixture.so')
   files=[vendor/'yaLVDC'/n for n in ('runOneInstruction.c','readAssemblies.c','processInterruptsAndIO.c')]
   built=subprocess.run([cc,'-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC','-I'+str(host),'-I'+str(root),'-I'+str(vendor/'yaLVDC'),str(source),*map(str,files),'-o',str(binary),'-lm'],capture_output=True,text=True);self.assertEqual(built.returncode,0,built.stderr)
   lib=ctypes.CDLL(str(binary))
   try:
    fn=lib.alias_icr_fixture;fn.argtypes=[ctypes.c_uint]*3;fn.restype=ctypes.c_uint
    for source in (0,0o200,0o400,0o600):
     for bit in range(26):
      word=1<<bit;self.assertEqual(fn(0o22|source,0,word),word,(source,bit,'set'));self.assertEqual(fn(0o26|source,(1<<26)-1,word),((1<<26)-1)^word,(source,bit,'reset'))
   finally:
    if os.name=='nt':
     import _ctypes
     _ctypes.FreeLibrary(lib._handle)
if __name__=='__main__':unittest.main()
