import copy,unittest
import test_ags_atca as fixtures
class AtcaPowerTests(unittest.TestCase):
 def model(self):
  fixture=fixtures.AtcaTests();return fixture.setup_vehicle(),fixture.state()
 def test_power_loss_clears_held_jet_words_immediately(self):
  m,s=self.model();m.step(.02,0o777777,s);self.assertTrue(any(m.ags_atca.words));fuel=m.rcs.fuel
  m.atca_power(False);self.assertEqual(m.ags_atca.words,[0,0]);self.assertEqual(m.ags_atca.until,m.elapsed)
  for _ in range(5):m.step(.02,0o777777,s)
  self.assertEqual(m.rcs.fuel,fuel);self.assertFalse(any(m.ags_atca.words))
 def test_restoration_uses_fresh_demand_not_stale_hold(self):
  m,s=self.model();m.step(.02,0o777777,s);m.atca_power(False);m.atca_power(True)
  s['ags_ports'][8:11]=[0,0,0];m.rate=[0,0,1];m.step(.02,0o777777,s)
  self.assertEqual(m.ags_atca.words,[0,0])
 def test_supply_restoration_does_not_clear_hardware_failure(self):
  m,s=self.model();m.ags_atca.config['failed']=True;m.atca_power(False);m.atca_power(True);m.step(.02,0o777777,s)
  self.assertTrue(m.ags_atca.config['failed']);self.assertEqual(m.rcs.fuel,10)
 def test_power_events_are_idempotent_and_invalid_changes_atomic(self):
  m,s=self.model();m.atca_power(False);m.atca_power(False);self.assertEqual(len(m.ags_atca.power_events),1);before=m.snapshot()
  with self.assertRaises(ValueError):m.atca_power(1)
  self.assertEqual(before,m.snapshot())
  for t in (float('nan'),-1.):
   with self.assertRaises(ValueError):m.ags_atca.set_power(True,t)
   self.assertEqual(before,m.snapshot())
if __name__=='__main__':unittest.main()
