import copy,unittest
from lm_flight_services import estimate
from lunar_environment import LunarEnvironment
from test_lm_ces_staging import configuration
from test_propulsion_separation import state
from test_ascent_engine import engine_config
class GuidanceCoastTests(unittest.TestCase):
 def model(self):
  c=configuration();c['flight_services']=estimate();c['ascent_engine']=engine_config();c['armed']=True;m=LunarEnvironment(c)
  for _ in range(10):m.step(.02,0o777777,state(False))
  for _ in range(10):m.step(.02,0o777777,state(True))
  return m
 def test_power_loss_advances_motion_and_closes_ascent_engine(self):
  m=self.model();self.assertGreater(m.ascent_engine.force,0);before=m.snapshot();m.isolate_guidance_power()
  for _ in range(10):m.coast_without_guidance(.02)
  self.assertGreater(m.elapsed,before['seconds']);self.assertNotEqual(m.position,before['position_m']);self.assertEqual(m.ascent_engine.force,0);self.assertFalse(m.flight_services.power_available);self.assertEqual(len(m.stage_events),1)
 def test_restore_does_not_reconnect_commands_or_validate_navigation(self):
  m=self.model();m.isolate_guidance_power();m.coast_without_guidance(.02);m.restore_quarantined_supply();m.restore_quarantined_supply();before=copy.deepcopy(m.snapshot())
  with self.assertRaisesRegex(ValueError,'requalification'):m.step(.02,0o775777,state(True))
  self.assertEqual(before,m.snapshot());m.coast_without_guidance(.02);self.assertEqual(m.ascent_engine.force,0);self.assertFalse(m.guidance_quarantine['navigation_valid']);self.assertEqual(len(m.guidance_quarantine['events']),2)
 def test_invalid_coast_is_atomic_and_requires_isolation(self):
  m=self.model()
  with self.assertRaises(ValueError):m.coast_without_guidance(.02)
  m.isolate_guidance_power();before=copy.deepcopy(m.snapshot())
  for dt in (0.,-.01,.1,float('nan'),True):
   with self.assertRaises(ValueError):m.coast_without_guidance(dt)
   self.assertEqual(before,m.snapshot())
 def test_connected_stage_and_duplicate_isolation_rejected(self):
  c=configuration();c['flight_services']=estimate();m=LunarEnvironment(c)
  with self.assertRaises(ValueError):m.isolate_guidance_power()
  m=self.model();m.isolate_guidance_power();before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):m.isolate_guidance_power()
  self.assertEqual(before,m.snapshot())
if __name__=='__main__':unittest.main()
