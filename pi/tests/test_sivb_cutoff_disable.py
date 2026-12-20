import unittest
from sivb_engine_relays import SivbEngineRelays,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration

class CutoffDisableTests(unittest.TestCase):
 def test_disable_only_second_channel_does_not_stop_engine(self):
  p=SivbEngineRelays(estimate());p.command(0o23,0);p.command(0o41,0)
  self.assertTrue(p.drive);p.command(0o54,0);self.assertTrue(p.drive)
  p.command(0o115,0);self.assertFalse(p.drive)
 def test_unpowered_inhibit_is_not_replayed_on_recovery(self):
  c=estimate();c['powered']=False;p=SivbEngineRelays(c);p.command(0o41,0)
  p.set_power(True,.1);p.command(0o23,.1);p.command(0o54,.1)
  self.assertFalse(p.drive);self.assertFalse(p.contacts['cutoff2_inhibit'])
 def test_failed_inhibit_and_welded_cutoff_cannot_hide_stop(self):
  for faults in ({'failed_open':['cutoff2_inhibit']},{'failed_closed':['cutoff2']}):
   c=estimate();c.update(faults);p=SivbEngineRelays(c)
   p.command(0o23,0);p.command(0o41,0);p.command(0o54,0);self.assertFalse(p.drive)
 def test_integrated_disabled_cutoff_keeps_burning_primary_still_stops(self):
  c=bench_configuration();c['stages']['SIVB']['engine_relays']=estimate();p=SaturnPropulsion(c)
  s=p.stages['SIVB'];s['commands']=[True];s['starts']=1;s['relays'].command(0o23,0)
  p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o41))
  p.advance(168/2048000);p.consume(dict(sequence=2,cycle=1,stage_mask=0o10000000,address=0o54))
  self.assertTrue(p.stages['SIVB']['commands'][0]);p.advance(.01)
  self.assertGreater(p.stages['SIVB']['burned'],0.)
  self.assertNotIn('SIVB/041',p.unmodeled)
  p._command('SIVB',0o115);self.assertFalse(p.stages['SIVB']['commands'][0])
if __name__=='__main__':unittest.main()
