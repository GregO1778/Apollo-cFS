import copy,unittest
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to

class LevelCutoffTests(unittest.TestCase):
 def model(self):
  c=bench_configuration();s=c['stages']['SIC'];s['fuel_kg']=1;s['oxidizer_kg']=2
  s['level_cutoff']=dict(fuel_kg=.9,oxidizer_kg=None,delay_s=.03,provenance='Estimated equivalent sensor fixture; 20 ms sampling bound')
  p=SaturnPropulsion(c);p.ground_ignite();return p
 def test_level_circuit_requires_original_enable_then_delays_with_finite_tail(self):
  p=self.model();advance_to(p,.2);s=p.stages['SIC'];self.assertTrue(any(s['commands']))
  self.assertFalse(s['level_cutoff_fired']);self.assertLess(s['fuel'],.9)
  p._command('SIC',0o23);p.advance(.22);due=s['level_cutoff_due'];self.assertAlmostEqual(due,.25)
  p.advance(.24);self.assertTrue(any(s['commands']));p.advance(.26)
  self.assertFalse(any(s['commands']));self.assertTrue(s['level_cutoff_fired']);self.assertGreater(max(s['fractions']),0)
  at_cut=s['fuel'];advance_to(p,1.0);self.assertLess(s['fuel'],at_cut);self.assertGreater(s['fuel'],0)
  self.assertEqual(sum(e['kind']=='level_cutoff' for e in p.events),1)
  self.assertEqual(len(p.drain_inputs()),1)
  self.assertAlmostEqual(p.mass+p.released_mass+sum(x['burned'] for x in p.stages.values()),p.initial_mass)
 def test_oxidizer_sensor_and_disabled_threshold(self):
  p=self.model();s=p.stages['SIC'];s['config']['level_cutoff'].update(fuel_kg=None,oxidizer_kg=1.9,delay_s=0)
  p._command('SIC',0o15);advance_to(p,.3)
  self.assertTrue(s['level_cutoff_fired']);self.assertGreater(s['oxidizer'],0)
 def test_invalid_sensor_definitions_are_rejected(self):
  for updates in (dict(fuel_kg=None),dict(fuel_kg=1),dict(delay_s=-1),dict(provenance='')):
   c=bench_configuration();c['stages']['SIC']['level_cutoff']=dict(fuel_kg=.9,oxidizer_kg=None,delay_s=.03,provenance='fixture',**{})
   c['stages']['SIC']['fuel_kg']=1;c['stages']['SIC']['level_cutoff'].update(updates)
   with self.assertRaises(ValueError):SaturnPropulsion(c)

if __name__=='__main__':unittest.main()
