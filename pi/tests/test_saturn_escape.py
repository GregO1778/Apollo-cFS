import copy,unittest
from unittest.mock import patch
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_eds_rates import estimate

from saturn_escape_fixture import configuration as fixture
class EscapeTests(unittest.TestCase):
 def run_for(self,p,seconds):
  for _ in range(round(seconds/.02)):p.advance(p.seconds+.02)
 def test_physical_rate_to_powered_escape_conserves_release_momentum(self):
  p=SaturnFlight(fixture());p.body.rate=[.5,0.,0.];self.run_for(p,.1)
  self.assertTrue(p.escape.released);self.assertEqual([b.name for b in p.bodies],['CM_ESCAPE']);self.assertTrue(p.tower['released'])
  record=p.release_records[0]['mechanics']
  for key in ('linear_momentum','angular_momentum_about_original_com'):
   for a,b in zip(record[key+'_before'],record[key+'_after']):self.assertAlmostEqual(a,b,places=7)
  initial=record['released']['mass_kg'];self.run_for(p,1.)
  self.assertAlmostEqual(p.escape.burned,1.);self.assertAlmostEqual(p.escape.fuel,0.);self.assertAlmostEqual(p.escape.impulse,100.);self.assertAlmostEqual(p.bodies[0].mass,initial-1.)
  self.assertTrue(p.bodies[0].snapshot()['model'].startswith('externally powered'));self.assertEqual(len(p.release_records),1)
 def test_redundancy_and_total_power_failure(self):
  for both in (False,True):
   c=fixture();c['escape']['circuits']['1']['powered']=False;c['escape']['circuits']['2']['powered']=not both
   p=SaturnFlight(c);p.body.rate=[.5,0,0];self.run_for(p,.2);self.assertEqual(p.escape.released,not both)
   if both:self.assertEqual(p.escape.burned,0.);self.assertEqual(p.bodies,[])
 def test_motor_failure_does_not_create_thrust_or_reconnect(self):
  c=fixture();c['escape']['motor_failed']=True;p=SaturnFlight(c);p.body.rate=[.5,0,0];self.run_for(p,.7)
  self.assertTrue(p.escape.released);self.assertEqual(p.escape.impulse,0.);self.assertEqual(p.escape.burned,0.);self.assertEqual(p.bodies[0].mass,20.)
 def test_restored_supply_recharges_before_release(self):
  c=fixture()
  for channel in c['escape']['circuits'].values():channel['powered']=False
  p=SaturnFlight(c);p.body.rate=[.5,0,0];self.run_for(p,.2);self.assertFalse(p.escape.released)
  p.set_escape_power(2,True);self.run_for(p,.02);self.assertFalse(p.escape.released);self.run_for(p,.02);self.assertTrue(p.escape.released)
 def test_motor_delta_velocity_matches_independent_rocket_equation(self):
  import math
  from saturn_escape import SaturnEscape
  from staging import ReleasedStage
  from rigid_body import RigidBody
  model=SaturnEscape(fixture()['escape']);model.released=True
  body=ReleasedStage('CM_ESCAPE',20.,[1000.,0.,0.],[0.,0.,0.],0.,1e-20,1.,RigidBody([[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],[1.,0.,0.,0.],[0.,0.,0.]))
  for _ in range(50):model.step_body(body,.02)
  self.assertAlmostEqual(body.velocity[0],100.*math.log(20./19.),delta=1e-5)
  self.assertAlmostEqual(model.impulse,100.);self.assertAlmostEqual(body.mass,19.)
 def test_nominal_rates_never_request_escape(self):
  p=SaturnFlight(fixture());self.run_for(p,.2);self.assertFalse(p.escape.requested);self.assertEqual(p.escape.burned,0.)
 def test_tower_jettison_inhibits_escape(self):
  p=SaturnFlight(fixture());p.propulsion.stages['SIC']['separation_due']=.01;p.propulsion.interstage_due=.03;self.run_for(p,.04);p.command_tower_jettison();self.run_for(p,.1);self.assertTrue(p.tower['released']);p.body.rate=[.5,0,0];self.run_for(p,.2);self.assertFalse(p.escape.released)
 def test_release_failure_rolls_back_power_and_all_bodies(self):
  p=SaturnFlight(fixture());p.body.rate=[.5,0,0];self.run_for(p,.06);before=p.snapshot()
  with patch('saturn_flight.ReleasedStage',side_effect=ValueError('failed construction')):
   with self.assertRaises(ValueError):self.run_for(p,.04)
  after=p.snapshot();after['fault']=None;self.assertEqual(before,after)
if __name__=='__main__':unittest.main()

