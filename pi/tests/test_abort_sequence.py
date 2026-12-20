import copy,unittest
from abort_sequence import AbortSequence,configuration
class AbortSequenceTests(unittest.TestCase):
 def test_source_delays_begin_at_actual_abort_initiation(self):
  a=AbortSequence(configuration());a.advance(5.,True);self.assertEqual(a.next_event(),16.)
  a.advance(15.99,True);self.assertFalse(any(a.outputs.values()));a.advance(16.,True);self.assertEqual(a.outputs,dict(canard=True,tower=False));self.assertEqual(a.next_event(),19.)
  a.advance(19.,True);self.assertTrue(a.outputs['tower']);a.advance(25.,True);self.assertEqual(len(a.events),2)
 def test_each_channel_resets_independently_on_power_loss(self):
  a=AbortSequence(configuration());a.advance(1.,True);a.advance(6.,True);a.set_power(1,False,6.);a.advance(12.,True);self.assertTrue(a.outputs['canard']);self.assertEqual(a.events[-1]['channels'],[2]);a.advance(15.,True);self.assertTrue(a.outputs['tower'])
 def test_total_loss_and_restoration_require_new_full_timer_interval(self):
  a=AbortSequence(configuration());a.advance(1.,True);a.advance(6.,True)
  for n in (1,2):a.set_power(n,False,6.)
  a.advance(30.,True);self.assertFalse(any(a.outputs.values()));a.set_power(2,True,30.);a.advance(30.,True);a.advance(40.99,True);self.assertFalse(a.outputs['canard']);a.advance(41.,True);self.assertTrue(a.outputs['canard']);a.advance(44.,True);self.assertTrue(a.outputs['tower'])
 def test_failed_channels_and_absent_abort_do_not_start(self):
  c=configuration()
  for ch in c['channels'].values():ch['failed']=True
  a=AbortSequence(c);a.advance(100.,True);self.assertIsNone(a.next_event());self.assertFalse(any(a.outputs.values()))
  a=AbortSequence(configuration());a.advance(100.,False);self.assertIsNone(a.next_event())
 def test_invalid_contact_time_and_config_preserve_state(self):
  a=AbortSequence(configuration());a.advance(5.,True);before=a.snapshot()
  for args in ((1,True,6.),(3,True,5.),(1,1,5.)):
   with self.assertRaises(ValueError):a.set_power(*args)
   self.assertEqual(a.snapshot(),before)
  for key,value in [('canard_delay_s',float('nan')),('tower_delay_s',1.),('provenance','')]:
   c=configuration();c[key]=value
   with self.assertRaises(ValueError):AbortSequence(c)
if __name__=='__main__':unittest.main()
