import copy,unittest
from unittest.mock import patch
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_stage_downlinks import estimate
class StageDownlinkTests(unittest.TestCase):
 def plant(self):
  c=configuration();c['stage_downlinks']=estimate(c['radius_m']);return SaturnFlight(c)
 def test_radio_battery_and_sequence_survive_real_separation(self):
  p=self.plant()
  for _ in range(30):p.advance(p.seconds+.02)
  before=p.stage_downlinks.radios['SIC'].snapshot();p.propulsion.stages['SIC']['separation_due']=p.seconds+.01;p.advance(p.seconds+.02)
  radio=p.stage_downlinks.radios['SIC'];self.assertTrue(p.stage_downlinks.detached['SIC']);self.assertLess(radio.battery_j,before['battery_j']);self.assertGreaterEqual(radio.sent,before['sent'])
  for _ in range(75):p.advance(p.seconds+.02)
  radio=p.stage_downlinks.radios['SIC'];self.assertEqual(radio.last_received['words']['SIC']['attached'],0);self.assertEqual(radio.last_received['words']['SII'],{})
  self.assertAlmostEqual(radio.used_j+radio.battery_j,radio.config['battery_j']);self.assertAlmostEqual(radio.last_link['distance_m'],radio.geometry(p.bodies[0].position,p.seconds)[0]);self.assertEqual(len(p.stage_downlinks.events),1)
 def test_failure_is_independent_and_not_reset_on_release(self):
  p=self.plant();p.stage_downlinks.radios['SIC'].config['powered']=False;p.propulsion.stages['SIC']['separation_due']=.01
  for _ in range(30):p.advance(p.seconds+.02)
  self.assertEqual(p.stage_downlinks.radios['SIC'].sent,0);self.assertGreater(p.stage_downlinks.radios['SII'].received,0)
 def test_impact_removes_power_without_recharging(self):
  p=self.plant();p.propulsion.stages['SIC']['separation_due']=.01;p.advance(.02);p.bodies[0].impact={'seconds':p.seconds};before=p.stage_downlinks.radios['SIC'].battery_j;p.advance(.04)
  self.assertFalse(p.stage_downlinks.radios['SIC'].config['powered']);self.assertEqual(p.stage_downlinks.radios['SIC'].battery_j,before)
 def test_failed_release_preserves_radio_and_energy(self):
  p=self.plant();p.propulsion.stages['SIC']['separation_due']=.01;before=p.stage_downlinks.snapshot()
  with patch('saturn_flight.ReleasedStage',side_effect=ValueError('release fault')):
   with self.assertRaises(ValueError):p.advance(.02)
  self.assertEqual(p.stage_downlinks.snapshot(),before)
 def test_transaction_copies_all_mutable_radio_state(self):
  p=self.plant();p.advance(.02);before=p.stage_downlinks.snapshot();q=p._transaction_copy();q.advance(.04);self.assertEqual(p.stage_downlinks.snapshot(),before);self.assertNotEqual(q.stage_downlinks.snapshot(),before)
if __name__=='__main__':unittest.main()
