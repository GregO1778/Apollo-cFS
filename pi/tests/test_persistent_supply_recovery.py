import copy,unittest
from unittest.mock import patch
import test_sensor_recovery as fixture
from guidance_persistent_supply import FaultEpisode
from ags_supply_fault_recovery import CASES
from ags_physical_recovery import execute
class PersistentSupplyTests(unittest.TestCase):
 def test_all_combinations_remain_blocked_until_repair(self):
  self.assertEqual(len(CASES),15)
  for kinds in CASES:
   m=fixture.SensorRecoveryTests().model();episode=FaultEpisode(m,kinds,lambda name:{'cycles':123});begin=m.elapsed
   for _ in range(10):episode.attempt();m.coast_without_guidance(.02)
   episode.attempt();episode.repair();before=copy.deepcopy(m.snapshot());m.restore_quarantined_supply()
   with self.subTest(kinds=kinds):
    self.assertAlmostEqual(m.elapsed,begin+.2);self.assertEqual(m.position,before['position_m']);self.assertEqual(m.rcs.fuel,before['rcs']['fuel_kg']);self.assertEqual(len(m.guidance_quarantine['events']),2);self.assertEqual(m.guidance_quarantine['events'][-1]['seconds'],m.elapsed);self.assertTrue(m.guidance_quarantine['events'][-1]['available']);self.assertEqual(len(episode.result()['attempts']),11)
 def test_bad_fault_selection_rejected_before_original_initialization(self):
  for kinds in ('failed',['failed'],('bad',),('failed','failed'),(True,)):
   with self.subTest(kinds=kinds),patch('ags_physical_recovery.RecoverySession',side_effect=AssertionError('must not initialize')),self.assertRaises(ValueError):execute(supply_faults=kinds)
 def test_switch_on_without_record_gets_actual_validated_epoch(self):
  m=fixture.SensorRecoveryTests().model();m.flight_services.supplies['ascent']['powered']=True;m.restore_quarantined_supply()
  self.assertEqual(m.guidance_quarantine['events'][-1]['seconds'],m.elapsed);before=copy.deepcopy(m.snapshot());m.restore_quarantined_supply();self.assertEqual(before,m.snapshot())
 def test_second_isolation_cannot_reuse_old_clock_anchor(self):
  m=fixture.SensorRecoveryTests().model();m.restore_quarantined_supply();m.flight_services.supplies['ascent']['powered']=False;before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):m.restore_quarantined_supply()
  self.assertEqual(before,m.snapshot())
if __name__=='__main__':unittest.main()
