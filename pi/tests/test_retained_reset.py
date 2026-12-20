"""Retained-core adapter reset: no flight-recovery claim."""
import ctypes,json,unittest
from original_runtime import Computer

class RetainedResetTests(unittest.TestCase):
 def test_agc_retains_core_and_clock_but_restarts_execution(self):
  for program in ('Luminary210','Artemis072'):
   c=Computer(program);c.advance(.2);before=c.status();memory=[c.lib.cpu_memory(b,o) for b in range(8) for o in range(256)]
   c.command(dict(command='retained_reset'));after=c.status();now=[c.lib.cpu_memory(b,o) for b in range(8) for o in range(256)]
   self.assertEqual(before['cycles'],after['cycles']);self.assertEqual(after['pc'],0o4000)
   self.assertEqual(now[2],memory[5]);self.assertEqual(now[5],0o4000)
   self.assertEqual([x for i,x in enumerate(memory) if i not in (2,5)],[x for i,x in enumerate(now) if i not in (2,5)])
   c.advance(.02);self.assertGreater(c.status()['cycles'],after['cycles'])
 def test_ags_retains_all_memory_and_clock(self):
  c=Computer('FP8');c.advance(.2);before=c.status();mem=[c.lib.cpu_memory(0,i) for i in range(4096)]
  c.command(dict(command='retained_reset'));after=c.status()
  self.assertEqual(mem,[c.lib.cpu_memory(0,i) for i in range(4096)]);self.assertEqual(before['cycles'],after['cycles'])
  self.assertEqual((after['a'],after['q'],after['index'],after['halt']),(0,0,0,0));self.assertTrue(all(x in (0,0o777777) for x in after['input_ports']))
  c.advance(.02);self.assertGreater(c.status()['cycles'],after['cycles'])
 def test_undrained_output_rejects_reset_without_mutation(self):
  c=Computer('Luminary210');self.assertEqual(c.lib.cpu_wire_enable(1),0);c.advance(.2);before=c.status()
  with self.assertRaises(ValueError):c.command(dict(command='retained_reset'))
  self.assertEqual(before,c.status())
 def test_reset_invalidates_radar_samples(self):
  c=Computer('Luminary210');c.lib.cpu_radar(1,123,1,0);self.assertNotEqual(json.loads(c.lib.cpu_radar_status())['ready_mask'],0)
  c.command(dict(command='retained_reset'));self.assertEqual(json.loads(c.lib.cpu_radar_status())['ready_mask'],0)
 def test_external_downlink_completion_survives_retained_restart(self):
  c=Computer('Luminary210');c.advance(2);c.lib.cpu_navigation_enable(1)
  def drain():
   word=ctypes.c_uint();cycle=ctypes.c_ulonglong();count=0
   while True:
    r=c.lib.cpu_navigation_pop(ctypes.byref(word),ctypes.byref(cycle));self.assertGreaterEqual(r,0)
    if not r:return count
    count+=1
  c.advance(.2);self.assertGreater(drain(),0)
  c.command(dict(command='retained_reset'));drain()
  c.advance(.2);self.assertGreater(drain(),0)
if __name__=='__main__':unittest.main()
