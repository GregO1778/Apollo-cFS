import math,random,unittest
from guidance_voltage import GuidanceVoltage,estimate
class VoltageBoundaryTests(unittest.TestCase):
 def make(self,**overrides):
  c=estimate();c.update(overrides);return GuidanceVoltage(c)
 def advance(self,v,duration,target,step=.02):
  remaining=duration
  while remaining>1e-14:
   dt=min(step,remaining);v.advance(dt,target);remaining-=dt
 def test_qualification_precedes_falling_recovery_threshold(self):
  v=self.make(initial_v=25.,initially_ready=False);self.advance(v,.09,25.);v.advance(.02,22.)
  self.assertTrue(v.ready);self.assertTrue(v.interrupted)
  self.assertEqual(len(v.events),1);self.assertEqual(v.events[0]['event'],'power_qualified');self.assertAlmostEqual(v.events[0]['seconds'],.1,places=12)
  self.assertLess(.1,.09+.04*math.log(3/2));self.assertLess(v.voltage,24.);self.assertGreater(v.voltage,20.)
 def test_qualification_and_dropout_in_one_segment_keep_causal_order(self):
  v=self.make(initial_v=25.,initially_ready=False,stable_s=.001);self.advance(v,.0009,25.);v.advance(.02,0.)
  self.assertEqual([e['event'] for e in v.events],['power_qualified','dropout']);self.assertAlmostEqual(v.events[0]['seconds'],.001,places=12);self.assertAlmostEqual(v.events[1]['seconds'],.0009+.04*math.log(25/20),places=12);self.assertFalse(v.ready);self.assertEqual(v.stable,0.)
 def test_already_qualified_cannot_requalify_before_its_dropout(self):
  for stable in (.001,.01,.1):
   v=self.make(stable_s=stable);v.advance(.02,0.)
   self.assertEqual([e['event'] for e in v.events],['dropout']);self.assertAlmostEqual(v.events[0]['seconds'],.04*math.log(28/20),places=12)
 def test_waveform_partition_and_event_order(self):
  rng=random.Random(221205)
  for tau in (.005,.02,.04,.2):
   for stable in (.001,.01,.1):
    for initial in (0.,20.,24.,25.):
     a=self.make(time_constant_s=tau,stable_s=stable,initial_v=initial,initially_ready=False);b=self.make(time_constant_s=tau,stable_s=stable,initial_v=initial,initially_ready=False)
     waveform=[25.,22.,28.,0.,24.,20.]+[rng.uniform(0,32) for _ in range(18)]
     for target in waveform:
      self.advance(a,.06,target);self.advance(b,.06,target,.001)
      self.assertEqual(a.ready,b.ready);self.assertAlmostEqual(a.voltage,b.voltage,places=10);self.assertAlmostEqual(a.stable,b.stable,places=10);self.assertEqual(len(a.events),len(b.events))
      for x,y in zip(a.events,b.events):self.assertEqual(x['event'],y['event']);self.assertAlmostEqual(x['seconds'],y['seconds'],places=10)
     self.assertTrue(all(x['seconds']<=y['seconds'] for x,y in zip(a.events,a.events[1:])))
 def test_physical_supply_qualification_keeps_navigation_quarantined(self):
  from test_guidance_power_coast import GuidanceCoastTests
  m=GuidanceCoastTests().model();m.isolate_guidance_power();m.energize_quarantined_supply();s=m.flight_services;s.guidance_voltage=self.make(initial_v=25.,initially_ready=False);s.supplies['ascent']['voltage_v']=25.
  for dt in (.02,.02,.02,.02,.01):m.coast_without_guidance(dt)
  m.flight_services.supplies['ascent']['voltage_v']=22.;m.coast_without_guidance(.02);s=m.flight_services
  self.assertTrue(s.guidance_voltage.ready);self.assertTrue(s.can_sustain_guidance());m.restore_quarantined_supply()
  self.assertFalse(m.guidance_quarantine['navigation_valid']);self.assertEqual(m.guidance_quarantine['sensor_delivery'],'disconnected');self.assertFalse(m.engine);self.assertFalse(m.guidance_quarantine['automatic_restart_permitted'])
if __name__=='__main__':unittest.main(verbosity=2)

