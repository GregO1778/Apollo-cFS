import copy,unittest
from lm_flight_services import LmFlightServices,estimate
from guidance_power_qualification import CASES,inject
from guidance_recovery_gate import assess
import test_sensor_recovery as sensor_fixture
import test_guidance_recovery_gate as gate_fixture

class PowerRecoveryTests(unittest.TestCase):
 def test_each_supply_fault_rejects_sensor_step_without_mutation(self):
  for name in CASES:
   m=sensor_fixture.SensorRecoveryTests().model();m.restore_quarantined_supply();inject(m.flight_services,name);before=copy.deepcopy(m.snapshot())
   with self.subTest(name=name),self.assertRaises(ValueError):m.recover_guidance_sensors(.02)
   self.assertEqual(before,m.snapshot())
 def test_each_supply_fault_rejects_control_connection(self):
  for name in CASES:
   f=gate_fixture.RecoveryGateTests();f.setUp();s=LmFlightServices(estimate());s.transferred=True;inject(s,name);f.plant.flight_services=s
   from lunar_environment import LunarEnvironment
   before=copy.deepcopy(s.snapshot());quarantine=copy.deepcopy(f.plant.guidance_quarantine)
   with self.subTest(name=name):
    self.assertFalse(assess(f.plant,f.proof)['passed'])
    with self.assertRaises(ValueError):LunarEnvironment.reconnect_guidance(f.plant,f.proof)
    self.assertEqual(before,s.snapshot());self.assertEqual(quarantine,f.plant.guidance_quarantine)
 def test_supply_switch_does_not_clear_fault_or_trip(self):
  for name in ('failed','tripped','empty','undervoltage'):
   m=sensor_fixture.SensorRecoveryTests().model();inject(m.flight_services,name);before=copy.deepcopy(m.snapshot())
   with self.assertRaises(ValueError):m.restore_quarantined_supply()
   self.assertEqual(before,m.snapshot())
   self.assertFalse(m.flight_services.can_sustain_guidance())
 def test_exact_current_and_voltage_limits_allow_healthy_recovery(self):
  m=sensor_fixture.SensorRecoveryTests().model();m.restore_quarantined_supply();s=m.flight_services.supplies['ascent'];s['voltage_v']=m.flight_services.config['minimum_voltage_v'];s['overcurrent_a']=m.flight_services.config['load_a']
  self.assertTrue(m.flight_services.can_sustain_guidance());before=m.elapsed;m.recover_guidance_sensors(.02);self.assertAlmostEqual(m.elapsed,before+.02)
 def test_interval_and_capacity_boundaries(self):
  s=LmFlightServices(estimate());s.transferred=True
  for dt in (0,-.02,.04,True,float('inf'),float('nan')):
   with self.subTest(dt=dt),self.assertRaises(ValueError):s.can_sustain_guidance(dt)
  inject(s,'endpoint-empty');self.assertFalse(s.can_sustain_guidance(.02));self.assertTrue(s.can_sustain_guidance(.01))
if __name__=='__main__':unittest.main()
