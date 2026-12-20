import copy,unittest
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to

class GroundStartTests(unittest.TestCase):
 def configuration(self):
  c=bench_configuration();s=c['stages']['SIC']
  s.update(ignition_delay_s=.035,ground_preflow=dict(fuel_kg=.02,oxidizer_kg=.1,provenance='Estimated symmetric pre-ignition expulsion'))
  return c
 def test_delayed_ignition_preflow_and_conservation(self):
  p=SaturnPropulsion(self.configuration());p.ground_ignite();p.advance(.02)
  s=p.stages['SIC'];self.assertEqual(s['impulse'],0)
  self.assertAlmostEqual(s['preflow_removed_kg'],.12*.02/.035)
  p.advance(.04)
  self.assertAlmostEqual(s['preflow_removed_kg'],.12)
  self.assertGreater(s['impulse'],0)
  self.assertEqual([e['seconds'] for e in p.events if e['kind']=='ignition_valve_open'],[.035])
  advance_to(p,.2);self.assertAlmostEqual(s['preflow_removed_kg'],.12)
  self.assertAlmostEqual(p.mass+s['burned'],p.initial_mass)
 def test_slicing_does_not_change_startup(self):
  a=SaturnPropulsion(self.configuration());b=SaturnPropulsion(self.configuration())
  for p in (a,b):p.ground_ignite()
  for i in range(10):a.advance((i+1)*.02)
  for i in range(40):b.advance((i+1)*.005)
  for k in ('fuel','oxidizer','burned','impulse','preflow_removed_kg'):
   self.assertAlmostEqual(a.stages['SIC'][k],b.stages['SIC'][k],places=9)
 def test_invalid_preflow_rejected(self):
  for update in ({'fuel_kg':300.},{'oxidizer_kg':-1.},{'provenance':''}):
   c=self.configuration();c['stages']['SIC']['ground_preflow'].update(update)
   with self.assertRaises(ValueError):SaturnPropulsion(c)
  c=self.configuration();c['stages']['SIC']['ignition_delay_s']=0.
  with self.assertRaises(ValueError):SaturnPropulsion(c)

if __name__=='__main__':unittest.main()
