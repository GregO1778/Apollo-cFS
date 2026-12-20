import itertools,unittest
from lm_ces_sequence import LmCesSequence
class RelayFaultTests(unittest.TestCase):
 def config(self,**faults):return dict(powered=True,abort_delay_s=.04,require_ags_engine_on=True,provenance='Engineering fault matrix',faults=faults)
 def test_all_256_power_mode_authority_shutdown_fault_combinations(self):
  for bits in itertools.product((False,True),repeat=8):
   powered,ags,on,quiet,abort,delay_open,fire_open,bypass=bits
   with self.subTest(bits=bits):
    c=self.config(delay_open=delay_open,fire_open=fire_open,delay_bypass=bypass);c['powered']=powered;m=LmCesSequence(c)
    ch=(0o1000 if ags else 0)|(0 if abort else 0o10)
    first=m.update(0,ch,quiet,on);final=m.update(.04,ch,quiet,on)
    authorized=powered and abort and (not ags or on)
    self.assertEqual(first,authorized and quiet and bypass and not delay_open and not fire_open)
    self.assertEqual(final,authorized and quiet and not delay_open and not fire_open)
    self.assertEqual(m.abort_latched,authorized)
 def test_open_delay_logs_once(self):
  m=LmCesSequence(self.config(delay_open=True))
  for i in range(100):m.update(i*.02,0o1000,True,True)
  self.assertEqual(len(m.events),1);self.assertIsNone(m.deadline)
 def test_bypass_cannot_defeat_shutdown_interlock(self):
  m=LmCesSequence(self.config(delay_bypass=True));self.assertFalse(m.update(0,0o1000,False,True));self.assertTrue(m.update(.02,0o1000,True,True))
 def test_released_abort_after_power_loss_cannot_rearm(self):
  m=LmCesSequence(self.config());m.update(0,0o1000,True,True);m.set_power(False,.02);m.set_power(True,.03)
  self.assertFalse(m.update(.1,0o1010,True,True));self.assertIsNone(m.deadline)
  self.assertFalse(m.update(.12,0o1000,True,True));self.assertFalse(m.update(.159,0o1000,True,True));self.assertTrue(m.update(.16,0o1000,True,True))
 def test_completed_pyrotechnics_not_reversed_by_power_loss(self):
  m=LmCesSequence(self.config());m.update(0,0o1000,True,True);m.update(.04,0o1000,True,True);m.set_power(False,.05);m.set_power(True,.06)
  self.assertTrue(m.update(.07,0o1010,True,False));self.assertEqual(sum(e['event']=='ces_stage_fire' for e in m.events),1)
 def test_fault_schema_rejected(self):
  for faults in ({'unknown':True},{'delay_open':1},{'fire_open':'true'}):
   with self.assertRaises(ValueError):LmCesSequence(self.config(**faults))
if __name__=='__main__':unittest.main()
