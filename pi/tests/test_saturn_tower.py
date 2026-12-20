import copy,json,unittest
from pathlib import Path
from saturn_flight import SaturnFlight
from saturn_tower_configuration import configure

class TowerTests(unittest.TestCase):
 def configuration(self):
  root=Path(__file__).resolve().parents[1]/'scenarios/as512-estimate-v10'
  c=json.loads((root/'vehicle_config.json').read_text());n=json.loads((root/'navigation_config.json').read_text())
  return c,n
 def test_split_preserves_initial_mass_geometry_and_iu(self):
  c,n=self.configuration();d,m,_=configure(c,n);a=SaturnFlight(c);b=SaturnFlight(d)
  self.assertAlmostEqual(a.properties['mass'],b.properties['mass'])
  for k in ('center','inertia'):
   aa=a.properties[k];bb=b.properties[k]
   if k=='inertia':aa=sum(aa,[]);bb=sum(bb,[])
   for x,y in zip(aa,bb):self.assertAlmostEqual(x,y,delta=max(1e-7,abs(x)*1e-12))
  for k in ('position_m','velocity_m_s'):
   aa=a.point_state('payload',n['offset_m'])[k];bb=b.point_state('payload',m['offset_m'])[k]
   for x,y in zip(aa,bb):self.assertAlmostEqual(x,y,places=8)
 def test_nominal_crew_command_cannot_release_on_pad(self):
  c,n=self.configuration();c,_,_=configure(c,n);p=SaturnFlight(c);before=p.snapshot()
  with self.assertRaises(ValueError):p.command_tower_jettison()
  self.assertEqual(p.snapshot(),before)
 def test_command_delay_release_mass_momentum_and_redundant_switch(self):
  c,n=self.configuration();c,_,_=configure(c,n);c.pop('pad');c['tower']['automatic_crew_after_aft_release_s']=None
  p=SaturnFlight(c)
  # Isolated component fixture: explicit already-separated lower structure.
  for name in ('SIC','SII'):
   s=p.propulsion.stages[name];s['attached']=False
  p.propulsion.interstage_released=True
  p.propulsion.initial_mass=p.propulsion.mass;p._recenter(p._properties(p._masses()))
  p.command_tower_jettison(1);due=p.tower['release_due'];p.command_tower_jettison(2)
  self.assertEqual(p.tower['release_due'],due);self.assertEqual(len(p.tower['requests']),1)
  for i in range(3):p.advance((i+1)*.02)
  self.assertTrue(p.tower['released']);self.assertEqual([b.name for b in p.bodies],['TOWER'])
  event=p.release_records[0]['mechanics']
  for a,b in zip(event['linear_momentum_before'],event['linear_momentum_after']):self.assertAlmostEqual(a,b,places=6)
  for a,b in zip(event['angular_momentum_about_original_com_before'],event['angular_momentum_about_original_com_after']):self.assertAlmostEqual(a,b,delta=1e-5)
  self.assertAlmostEqual(p.propulsion.released_mass,4129.)
  self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)
  p.command_tower_jettison(2);self.assertEqual(len(p.bodies),1)

if __name__=='__main__':unittest.main()
