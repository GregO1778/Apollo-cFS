import unittest,math,tempfile,shutil
from pathlib import Path
from lvdc_hardware_history import interpret,source_manifest,PINS,FUNCTIONS
from lvdc_downlink_history import Decoder

def emit(d,address,value):return d.consume(dict(sequence=d.sequence+1,cycle=d.cycle+1,address=address,value=value))
class LvdaHardwareHistoryTests(unittest.TestCase):
 def test_all_source_address_aliases_keep_physical_destination(self):
  for port,name in FUNCTIONS.items():
   for source in (0,0o200,0o400,0o600):
    d=Decoder();r=emit(d,port|source,0);self.assertEqual(r['kind'],'hardware_command');self.assertEqual(r['function'],name);self.assertEqual(r['hardware_address'],port);self.assertEqual(r['address'],port|source);self.assertIsNone(r['mode']);self.assertFalse(r['physical_response_verified'])
 def test_all_ladder_words_and_aliases_preserve_sign_and_scale(self):
  for port in (0o146,0o152,0o156):
   for alias in (0,0o200,0o400,0o600):
    for word in range(512):
     r=interpret(port|alias,word);self.assertEqual(r['units'],'rad');self.assertEqual(r['negative_zero'],word==256);self.assertEqual(r['value'],math.radians(.06*((-1 if word&256 else 1)*(word&255))))
   r=interpret(port,512);self.assertTrue(r['invalid_ladder_word']);self.assertFalse(r['physical_units_known'])
 def test_timer_load_width_and_nominal_tick_are_explicit(self):
  for port in (0o62,0o76):
   for word in (0,1,8191,8192,(1<<26)-1):
    r=interpret(port,word);self.assertEqual(r['count'],word&8191);self.assertEqual(r['tick_seconds'],dict(numerator=1008,denominator=2048000));self.assertEqual(r['units'],'timer_counts')
 def test_interrupt_reset_and_clamp_are_commands_not_response(self):
  r=interpret(0o632,(1<<26)-1);self.assertEqual(r['reset_mask'],(1<<26)-2);self.assertTrue(r['master_interrupt_latch_clear']);self.assertFalse(r['physical_response_verified'])
  r=interpret(0o172,12345);self.assertEqual(r['commanded_attitude_error_rad'],[0.,0.,0.]);self.assertNotIn('value',r)
 def test_hardware_commands_do_not_change_telemetry_mode(self):
  d=Decoder();emit(d,6,3<<20)
  for port in FUNCTIONS:emit(d,port,0)
  self.assertEqual(d.mode,3);self.assertEqual(d.hardware,len(FUNCTIONS));self.assertEqual(d.raw,0)
 def test_unknown_outputs_and_invalid_width_are_not_invented(self):
  d=Decoder();self.assertEqual(emit(d,0o10,1)['kind'],'unclassified_output');self.assertEqual(d.raw,1)
  for args in ((0o1000,0),(-1,0),(0o152,1<<26),(True,0),(0o152,True)):self.assertIsNone(interpret(*args))
 def test_changed_source_is_rejected(self):
  root=Path(__file__).resolve().parents[1]
  with tempfile.TemporaryDirectory() as temp:
   dest=Path(temp)
   for name in PINS:
    p=dest/name;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/name,p)
   self.assertEqual(source_manifest(dest),PINS)
   p=dest/next(iter(PINS));p.write_bytes(p.read_bytes()+b'\nchanged')
   with self.assertRaisesRegex(ValueError,'source changed'):source_manifest(dest)
if __name__=='__main__':unittest.main()
