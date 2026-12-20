import copy,unittest
import test_guidance_power_coast as coast_fixture
import test_ags_atca as atca_fixture
from ags_atca import AgsAtca,estimate
from test_propulsion_separation import state
class SensorRecoveryTests(unittest.TestCase):
 def model(self):
  m=coast_fixture.GuidanceCoastTests().model();m.rcs=atca_fixture.AtcaTests().setup_vehicle().rcs;m.ags_atca=AgsAtca(estimate());m.isolate_guidance_power();m.coast_without_guidance(.02);return m
 def test_supply_required_before_reacquisition(self):
  m=self.model();before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):m.recover_guidance_sensors(.02)
  self.assertEqual(before,m.snapshot())
 def test_failed_manual_control_stays_isolated(self):
  m=self.model();m.restore_quarantined_supply();m.ags_atca.config['failed']=True;before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):m.recover_guidance_sensors(.02)
  self.assertEqual(before,m.snapshot())
 def test_fresh_sensors_without_automatic_reconnection(self):
  m=self.model();m.restore_quarantined_supply();before=m.elapsed;signal=m.recover_guidance_sensors(.02)
  self.assertAlmostEqual(m.elapsed,before+.02);self.assertEqual(m.guidance_quarantine['sensor_delivery'],'reacquiring');self.assertIn('pipa',signal);self.assertIn('asa',signal)
  with self.assertRaises(ValueError):m.step(.02,0o775777,state(True))
 def test_bad_interval_leaves_vehicle_unchanged(self):
  m=self.model();m.restore_quarantined_supply();before=copy.deepcopy(m.snapshot())
  for dt in (0,-.02,.1,float('nan'),True):
   with self.assertRaises(ValueError):m.recover_guidance_sensors(dt)
   self.assertEqual(before,m.snapshot())
if __name__=='__main__':unittest.main()

