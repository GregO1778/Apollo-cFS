import unittest
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to

class PressureSwitchTests(unittest.TestCase):
 def test_engine_out_does_not_authorize_hot_separation(self):
  c=bench_configuration();c['stages']['SIC'].update(engine_out_fraction=.9,separation_thrust_fraction=.02)
  p=SaturnPropulsion(c);p.ground_ignite();advance_to(p,1)
  s=p.stages['SIC'];s['cutoff_enabled']=True;s['armed'].add(1);p._stop('SIC');p.advance(1.02)
  self.assertTrue(s['engine_out_sent']);self.assertGreater(max(s['fractions']),.02)
  with self.assertRaisesRegex(ValueError,'before engine shutdown'):p._separate('SIC',1)
  advance_to(p,1.5);p._separate('SIC',1);advance_to(p,1.6)
  self.assertFalse(s['attached'])
 def test_invalid_release_fraction_rejected(self):
  for v in (0,-1,1,float('nan'),True):
   c=bench_configuration();c['stages']['SIC']['separation_thrust_fraction']=v
   with self.assertRaises(ValueError):SaturnPropulsion(c)

if __name__=='__main__':unittest.main()
