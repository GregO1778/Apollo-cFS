"""Adapter-only counter fixture; never patches a mission image or runtime API."""
import ctypes
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from original.agc_compat import generate

APP=Path(__file__).resolve().parents[1]


class GyroClockTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cc=__import__('shutil').which('gcc') if os.name=='nt' else shutil.which('gcc')
        if not cc or not Path(cc).is_file():raise RuntimeError('C compiler required for gyro clock acceptance')
        cls.directory=tempfile.TemporaryDirectory(prefix='gyro-clock-',dir=APP/'validation')
        folder=Path(cls.directory.name);source=folder/'fixture.c'
        host=(APP/'original/agc_host.c').as_posix()
        source.write_text('#include "'+host+'"\n'+'''
void test_configure(unsigned word,unsigned count,unsigned long long cycle){
  memset(&cpu,0,sizeof(cpu)); wire_reset(); cpu_wire_enable(1);
  cpu.CycleCounter=cycle; cpu.InputChannel[014]=word;
  cpu.Erasable[0][RegGYROCTR]=count;
  cpu.Erasable[0][RegZ]=04000;
  cpu.Fixed[2][0]=000004; /* INHINT */
  cpu.Fixed[2][1]=04001; /* TC self: this fixture is limited to 10 ms. */
}
unsigned test_remaining(void){return cpu.Erasable[0][RegGYROCTR];}
unsigned test_channel14(void){return cpu.InputChannel[014];}
''')
        lib=folder/('fixture.dll' if os.name=='nt' else 'fixture.so')
        generated=generate(APP/'original');vendor=APP/'original/vendor/yaAGC'
        env={**os.environ,'TMP':str(folder),'TEMP':str(folder)}
        subprocess.run([cc,'-O2','-shared','-fcommon','-static-libgcc' if os.name=='nt' else '-fPIC',
                        '-I'+str(vendor),str(source),str(generated),str(vendor/'agc_engine_init.c'),
                        '-o',str(lib),'-lm'],check=True,capture_output=True,env=env)
        cls.lib=ctypes.CDLL(str(lib));cls.lib.test_configure.argtypes=[ctypes.c_uint,ctypes.c_uint,ctypes.c_ulonglong]
        cls.lib.cpu_wire_pop.argtypes=[ctypes.POINTER(ctypes.c_uint),ctypes.POINTER(ctypes.c_uint),
                                      ctypes.POINTER(ctypes.c_ulonglong),ctypes.POINTER(ctypes.c_ulonglong)]

    @classmethod
    def tearDownClass(cls):
        if os.name=='nt':
            import _ctypes
            _ctypes.FreeLibrary(cls.lib._handle)
        del cls.lib
        cls.directory.cleanup()

    def frames(self):
        result=[];a=ctypes.c_uint();v=ctypes.c_uint();c=ctypes.c_ulonglong();s=ctypes.c_ulonglong()
        while True:
            n=self.lib.cpu_wire_pop(ctypes.byref(a),ctypes.byref(v),ctypes.byref(c),ctypes.byref(s))
            self.assertGreaterEqual(n,0)
            if not n:return result
            if a.value==0o177:result.append((c.value,v.value))

    def test_all_phases_axes_and_polarities_emit_individual_pulses(self):
        for phase in range(80):
            for axis in (0o100,0o200,0o300):
                for sign in (0,0o400):
                    word=0o1040|axis|sign
                    self.lib.test_configure(word,16,phase)
                    self.assertEqual(self.lib.cpu_step(600),600)
                    expected=[(c,((word&0o740)<<6)|1) for c in range(phase+1,phase+601)
                              if c*3//80!=(c-1)*3//80][:16]
                    self.assertEqual(self.frames(),expected)
                    self.assertEqual(self.lib.test_remaining(),0)
                    self.assertFalse(self.lib.test_channel14()&0o1000)

    def test_inactive_counter_does_not_emit_or_decrement(self):
        self.lib.test_configure(0o140,16,0);self.lib.cpu_step(600)
        self.assertEqual(self.frames(),[]);self.assertEqual(self.lib.test_remaining(),16)

    def test_reload_epoch_does_not_inherit_timer_phase(self):
        sequences=[]
        for phase in (7,0,75,0):
            self.lib.test_configure(0o1140,16,phase);self.lib.cpu_step(600);sequences.append(self.frames())
        self.assertEqual(sequences[1],sequences[3])


if __name__=='__main__':unittest.main()
