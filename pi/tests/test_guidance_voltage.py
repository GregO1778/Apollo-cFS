import copy,math,unittest
from guidance_voltage import GuidanceVoltage,estimate
from lm_flight_services import LmFlightServices,estimate as eps
import test_guidance_power_coast as coast
class VoltageTests(unittest.TestCase):
 def test_exact_response_crossing_and_partition_invariance(self):
  a=GuidanceVoltage(estimate());b=GuidanceVoltage(estimate())
  for target,count in ((0.,10),(28.,20),(22.,10),(0.,10),(28.,20)):
   for _ in range(count):
    a.advance(.02,target)
    for _ in range(4):b.advance(.005,target)
   self.assertAlmostEqual(a.voltage,b.voltage,places=11);self.assertEqual(a.ready,b.ready)
  self.assertAlmostEqual(a.events[0]['seconds'],.04*math.log(28/20),places=12)
  for x,y in zip(a.events,b.events):self.assertEqual(x['event'],y['event']);self.assertAlmostEqual(x['seconds'],y['seconds'],places=11)
 def test_hysteresis_and_bounce_restart_qualification(self):
  c=estimate();c.update(initial_v=24.,initially_ready=False);v=GuidanceVoltage(c)
  for _ in range(4):v.advance(.02,28.)
  self.assertFalse(v.ready);v.advance(.02,0.);self.assertEqual(v.stable,0.)
  for _ in range(20):v.advance(.02,28.)
  self.assertTrue(v.ready)
  for _ in range(20):v.advance(.02,22.)
  self.assertTrue(v.ready)
 def test_invalid_parameters_and_inputs_are_atomic(self):
  for key in ('time_constant_s','stable_s','dropout_v','recovery_v'):
   c=estimate();c[key]=0
   with self.assertRaises(ValueError):GuidanceVoltage(c)
  v=GuidanceVoltage(estimate());before=v.snapshot()
  for dt,target in ((0,28),(.03,28),(.02,-1),(.02,float('nan')),(True,28)):
   with self.assertRaises(ValueError):v.advance(dt,target)
   self.assertEqual(v.snapshot(),before)
 def test_supply_settling_blocks_early_recovery(self):
  m=coast.GuidanceCoastTests().model();m.flight_services.guidance_voltage=GuidanceVoltage(estimate());m.isolate_guidance_power()
  for _ in range(10):m.coast_without_guidance(.02)
  before=m.snapshot()
  with self.assertRaises(ValueError):m.restore_quarantined_supply()
  self.assertEqual(before,m.snapshot());m.energize_quarantined_supply()
  for _ in range(5):
   m.coast_without_guidance(.02)
   with self.assertRaises(ValueError):m.restore_quarantined_supply()
  for _ in range(10):m.coast_without_guidance(.02)
  m.restore_quarantined_supply();self.assertEqual(m.guidance_quarantine['sensor_delivery'],'disconnected')
 def test_core_loss_latches_and_blocks_power_and_sensor_recovery(self):
  m=coast.GuidanceCoastTests().model();m.declare_guidance_core_loss(('LM',));m.declare_guidance_core_loss(('AGS',));m.energize_quarantined_supply();m.coast_without_guidance(.02);before=m.snapshot()
  for call in (m.restore_quarantined_supply,lambda:m.recover_guidance_sensors(.02),lambda:m.reconnect_guidance({})):
   with self.assertRaisesRegex(ValueError,'Cold-core'):call()
   self.assertEqual(m.snapshot(),before)
  self.assertEqual(m.guidance_quarantine['core_loss'],['AGS','LM']);self.assertFalse(m.guidance_quarantine['navigation_valid']);self.assertFalse(m.ags_atca.config['powered'] if m.ags_atca else False)
 def test_optional_model_is_connected_to_services(self):
  c=eps();c['guidance_voltage']=estimate();s=LmFlightServices(c);s.supplies['descent']['powered']=False
  for k in range(1,11):s.advance(k*.02)
  self.assertFalse(s.guidance_available);s.supplies['descent']['powered']=True
  self.assertFalse(s.can_sustain_guidance())
  for k in range(11,31):s.advance(k*.02)
  self.assertTrue(s.can_sustain_guidance());self.assertIn('guidance_voltage',s.snapshot())
