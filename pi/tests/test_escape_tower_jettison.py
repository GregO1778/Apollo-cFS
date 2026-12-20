import copy,math,unittest
from saturn_escape_fixture import configuration as escape_fixture
from saturn_flight import SaturnFlight

def configuration():
 c=escape_fixture();c['body_rate_rad_s']=[.5,0.,0.]
 c['escape']['tower_jettison']=dict(circuits={str(i):dict(powered=True,failed=False,delay_s=.03) for i in (1,2)},response=dict(threshold=.5,discharge_tau_s=.02,provenance='Estimated independent jettison firing stores'),motor=dict(armed=True,failed=False,fuel_kg=.1,impulse_n_s=10.,duration_s=.1,direction_body=[1.,0.,0.],lever_body_m=[0.,0.,0.],provenance='Small finite tower motor bench'),cm_inertia_kg_m2=[[10.,0.,0.],[0.,20.,0.],[0.,0.,20.]],separation_body_m=[2.,0.,0.],application_point_body_m=[0.,0.,0.],retained_impulse_body_ns=[-1.,0.,0.],simulated_crew_delay_s=.8,provenance='Synthetic crew request after burnout, explicit fixed CM inertia and two-metre component separation')
 return c

def advance(p,seconds):
 for _ in range(round((seconds-p.seconds)/.02)):p.advance(p.seconds+.02)

class AbortTowerTests(unittest.TestCase):
 def test_actual_escaped_body_split_conserves_momentum_and_consumes_finite_motor(self):
  p=SaturnFlight(configuration());advance(p,1.5);j=p.escape.jettison
  self.assertTrue(j.released);self.assertEqual([x.name for x in p.bodies],['CM_ABORT','ESCAPE_TOWER'])
  for key in ('linear_momentum','angular_momentum_about_original_com'):
   for a,b in zip(j.record[key+'_before'],j.record[key+'_after']):self.assertAlmostEqual(a,b,places=9)
  self.assertAlmostEqual(sum(x.mass for x in p.bodies),18.9);self.assertAlmostEqual(j.motor.burned,.1);self.assertAlmostEqual(j.motor.impulse,10.)
  for b in p.bodies:self.assertAlmostEqual(b.seconds,p.seconds,places=9)
  self.assertGreater(math.dist(p.bodies[0].position,p.bodies[1].position),2.)
  self.assertEqual(len(p.release_records),1);self.assertEqual(len([e for e in j.events if e['event']=='abort_tower_released']),1)
 def test_canard_and_power_history_follow_actual_jettisoned_tower(self):
  from test_escape_canard import configuration as canard,air
  c=configuration();c['escape']['canard']=canard();c['escape']['canard']['surfaces'][0]['drag_area_m2']=.01;c['atmosphere']=air();p=SaturnFlight(c);advance(p,1.5)
  a=p.escape.canard;j=p.escape.jettison;self.assertEqual(a.attachment,'ESCAPE_TOWER');self.assertTrue(j.released)
  self.assertAlmostEqual(a.config['surfaces'][0]['lever_body_m'][0],2.-10./j.record['prior_mass_kg']*2.);self.assertTrue(any(a.force));self.assertEqual(a.events[-1]['event'],'canards_departed_with_tower')
  self.assertLess(a.deployed_at,j.record['seconds']);self.assertAlmostEqual(a.power.seconds,p.seconds)
 def test_backup_firing_and_total_power_inhibition(self):
  for backup in (True,False):
   c=configuration();circuits=c['escape']['tower_jettison']['circuits'];circuits['1']['powered']=False;circuits['2']['powered']=backup;p=SaturnFlight(c);advance(p,1.5)
   self.assertEqual(p.escape.jettison.released,backup)
   if not backup:self.assertEqual([x.name for x in p.bodies],['CM_ESCAPE']);self.assertEqual(p.escape.jettison.motor.burned,0.)
 def test_restored_jettison_supply_requires_new_charging_delay(self):
  c=configuration()
  for channel in c['escape']['tower_jettison']['circuits'].values():channel['powered']=False
  p=SaturnFlight(c);advance(p,.9);self.assertFalse(p.escape.jettison.released);p.set_abort_tower_power(2,True);advance(p,.92);self.assertFalse(p.escape.jettison.released);advance(p,.94);self.assertTrue(p.escape.jettison.released)
 def test_motor_failure_releases_but_does_not_invent_impulse(self):
  c=configuration();c['escape']['tower_jettison']['motor']['failed']=True;p=SaturnFlight(c);advance(p,1.5)
  self.assertTrue(p.escape.jettison.released);self.assertEqual(p.escape.jettison.motor.impulse,0.);self.assertAlmostEqual(sum(x.mass for x in p.bodies),19.)
 def test_manual_request_requires_actual_release_and_burnout(self):
  c=configuration();c['escape']['tower_jettison']['simulated_crew_delay_s']=None;p=SaturnFlight(c)
  with self.assertRaises(ValueError):p.command_abort_tower_jettison()
  advance(p,.2)
  with self.assertRaises(ValueError):p.command_abort_tower_jettison()
  advance(p,.8);p.command_abort_tower_jettison();advance(p,1.2);self.assertTrue(p.escape.jettison.released)
  old=p.snapshot();p.command_abort_tower_jettison();self.assertEqual(old,p.snapshot())
 def test_unrealizable_inertia_rolls_back_whole_boundary(self):
  c=configuration();c['escape']['tower_jettison']['cm_inertia_kg_m2']=[[100.,0.,0.],[0.,100.,0.],[0.,0.,100.]];c['escape']['tower_jettison']['simulated_crew_delay_s']=None;p=SaturnFlight(c);advance(p,.8);p.command_abort_tower_jettison();advance(p,.82);before=p.snapshot()
  with self.assertRaises(ValueError):advance(p,.84)
  after=p.snapshot();after['fault']=None;self.assertEqual(before,after)
if __name__=='__main__':unittest.main()
