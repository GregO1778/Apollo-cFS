"""Source-defined independent stop flip-flops and original FP8 word handshake."""
import ctypes,hashlib,json,os,shutil,subprocess,tempfile,unittest
from pathlib import Path
from ags_downlink_history import Decoder

class AgsTelemetryHandshakeTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.root=Path(__file__).resolve().parents[1];original=cls.root/'original';vendor=original/'vendor'
  cls.temp=tempfile.TemporaryDirectory();cls.addClassCleanup(cls.temp.cleanup);folder=Path(cls.temp.name)
  fixture=folder/'fixture.c';fixture.write_text('''#include "ags_host.c"
unsigned telemetry_instruction_fixture(unsigned address,unsigned discrete,unsigned value){
 memset(&cpu,0,sizeof(cpu));core_lost=0;wire_reset();cpu.Next20msSignal=20480;
 cpu.InputPorts[IO_2020]=discrete;cpu.InputPorts[IO_6200]=0123456;
 cpu.Accumulator=value;cpu.Memory[0]=(066<<12)|address;
 if(cpu_step(1))return ~0u;
 if(cpu.InputPorts[IO_6200]!=0123456)return ~1u;
 return (unsigned)cpu.InputPorts[IO_2020];
}
''')
  cc=os.environ.get('CC') or (__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc'))
  if not cc:raise RuntimeError('A C compiler is required for hardware qualification')
  binary=folder/('fixture.dll' if os.name=='nt' else 'fixture.so')
  build=subprocess.run([cc,'-O2','-fcommon','-shared','-static-libgcc' if os.name=='nt' else '-fPIC','-I'+str(original),'-I'+str(vendor/'yaAGS'),'-I'+str(vendor/'yaAGC'),str(fixture),str(vendor/'yaAGS/aea_engine.c'),str(vendor/'yaAGS/aea_engine_init.c'),'-o',str(binary),'-lm'],capture_output=True,text=True)
  if build.returncode:raise RuntimeError(build.stderr)
  cls.lib=ctypes.CDLL(str(binary))
  if os.name=='nt':
   import _ctypes
   cls.addClassCleanup(_ctypes.FreeLibrary,cls.lib._handle)
  cls.lib.telemetry_instruction_fixture.argtypes=[ctypes.c_uint]*3;cls.lib.telemetry_instruction_fixture.restype=ctypes.c_uint
  cls.lib.cpu_load.argtypes=[ctypes.c_char_p];cls.lib.cpu_cycles.restype=ctypes.c_ulonglong
 def test_output_instructions_preserve_downlink_and_all_unrelated_contacts(self):
  for contacts in range(256):
   for low in (0,0o777):
    word=(contacts<<9)|low
    for address in (0o6100,0o6200):
     for value in (0,1,0o377777,0o400000,0o777777):
      expected=word|0o100000 if address==0o6200 else word
      self.assertEqual(self.lib.telemetry_instruction_fixture(address,word,value),expected)
 def test_original_fp8_full_list_receiver_outage_and_recovery(self):
  image=self.root/'original/programs/FP8/FP8.bin';identity=hashlib.sha256(image.read_bytes()).hexdigest();lib=self.lib
  self.assertEqual(lib.cpu_load(str(image).encode()),0);self.assertEqual(lib.cpu_wire_enable(1),0)
  decoder=Decoder(root=self.root);events=[];a=ctypes.c_uint();v=ctypes.c_uint();c=ctypes.c_ulonglong();s=ctypes.c_ulonglong()
  for tick in range(1,301):
   for port in range(0o11,0o17):self.assertEqual(lib.cpu_port_packet(port,640),0)
   self.assertEqual(lib.cpu_step(max(0,tick*20480-lib.cpu_cycles())),0)
   while True:
    status=lib.cpu_wire_pop(ctypes.byref(a),ctypes.byref(v),ctypes.byref(c),ctypes.byref(s));self.assertGreaterEqual(status,0)
    if status==0:break
    event=decoder.consume(dict(address=a.value,value=v.value,cycle=c.value,sequence=s.value))
    if event and event['kind']=='telemetry_field':events.append(event)
   before=lib.cpu_input_read(4)
   if 50<=tick<150 or tick>=200:self.assertEqual(lib.cpu_input_bit(4,15,0),0)
   after=lib.cpu_input_read(4);self.assertEqual(before&~0o100000,after&~0o100000)
   self.assertTrue(after&0o200000,'Output telemetry must not invent PGNS input')
  self.assertEqual({e['identification']['identifier'] for e in events},set(range(1,51)))
  times=[e['cycle']/1024000 for e in events]
  self.assertFalse(any(t<1 or 3.1<t<4 for t in times));self.assertGreater(sum(t>4.1 for t in times),50)
  for key in ('orphan_data','overwritten_ids','unclassified'):self.assertEqual(decoder.status()[key],0)
  self.assertEqual(hashlib.sha256(image.read_bytes()).hexdigest(),identity)

if __name__=='__main__':unittest.main()
