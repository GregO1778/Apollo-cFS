import copy,unittest
from lunar_environment import LunarEnvironment,RADIUS
from descent_acceptance import configuration as propulsion
from staging import AttachedStage

def fixture(fuel=2):
 c=propulsion();c.pop('rigid_body');c.pop('instrument_locations')
 c.update(dry_mass_kg=2500,fuel_kg=10,attached_stage=dict(name='Synthetic descent stage',dry_mass_kg=500,fuel_kg=fuel,separation_impulse_body_n_s=[30,0,0],carries_landing_radar=True,carries_descent_engine=True))
 return c
def state(on=True):return dict(channel30=0,channel11=0o10000 if on else 0o20000,channel12=0o1000,channel32=0o77777,throttle=dict(positive=0,negative=0,zero=0))

class PropulsionSeparationTests(unittest.TestCase):
 def test_stage_fuel_is_consumed_without_crossfeed(self):
  m=LunarEnvironment(fixture());m.step(.02,0o777777,state())
  self.assertEqual(m.fuel,10);self.assertLess(m.stage.fuel,2)
  self.assertAlmostEqual(m.attached,500+m.stage.fuel)
  self.assertAlmostEqual(2-m.stage.fuel,m.descent_engine.burned)
  self.assertEqual(m.snapshot()['propulsion_attachment']['owner'],'attached-stage')
 def test_empty_stage_cannot_use_retained_reserve(self):
  m=LunarEnvironment(fixture(0))
  for _ in range(5):m.step(.02,0o777777,state())
  self.assertFalse(m.engine);self.assertEqual(m.fuel,10);self.assertEqual(m.descent_engine.burned,0)
 def test_final_stage_fuel_limits_impulse_and_mass(self):
  m=LunarEnvironment(fixture(1e-6));m.step(.02,0o777777,state())
  self.assertEqual(m.stage.fuel,0);self.assertEqual(m.attached,500)
  self.assertAlmostEqual(m.descent_engine.force*.02,1e-6*300*9.80665)
  m.step(.02,0o777777,state());self.assertFalse(m.engine);self.assertEqual(m.fuel,10)
 def test_powered_and_tail_separation_fail_without_mutation(self):
  m=LunarEnvironment(fixture());m.step(.02,0o777777,state())
  for on in (True,False):
   m.step(.02,0o777777,state(on));before=copy.deepcopy(m.snapshot())
   with self.assertRaisesRegex(ValueError,'finish shutdown'):m.separate()
   self.assertEqual(m.snapshot(),before)
 def test_release_conserves_mass_momentum_and_disconnects_forever(self):
  m=LunarEnvironment(fixture());m.step(.02,0o777777,state())
  for _ in range(200):m.step(.02,0o777777,state(False))
  mass=m.dry+m.fuel+m.attached;velocity=m.velocity[:];fuel=m.stage.fuel
  m.separate();event=m.stage_events[-1];released=m.released_body
  self.assertAlmostEqual(event['released_fuel_kg'],fuel)
  self.assertAlmostEqual(event['retained_mass_kg']+released.mass,mass)
  for i in range(3):self.assertAlmostEqual((m.dry+m.fuel)*m.velocity[i]+released.mass*released.velocity[i],mass*velocity[i],places=8)
  self.assertTrue(event['descent_propulsion_detached']);self.assertFalse(m.radar.landing_available)
  engine=copy.deepcopy(m.descent_engine.snapshot());s=state();s['throttle']['positive']=1000
  for _ in range(20):m.step(.02,0o777777,s)
  self.assertFalse(m.engine);self.assertEqual(m.fuel,10);self.assertEqual(m.stage.fuel,fuel)
  self.assertEqual(m.descent_engine.snapshot(),engine);self.assertGreater(m.released_body.steps,0)
  self.assertFalse(m.snapshot()['propulsion_attachment']['ascent_engine_available'])
 def test_rigid_gimbal_detaches_and_ignores_later_drive(self):
  from test_rigid_body import fixture as rigid_fixture
  from descent_acceptance import configuration
  c=rigid_fixture();p=configuration(True)
  c.update(main_engine_control='pgns',descent_engine=p['descent_engine'],descent_gimbal=p['descent_gimbal'])
  c['attached_stage']['carries_descent_engine']=True
  m=LunarEnvironment(c);m.step(.02,0o777777,state(False));angle=m.descent_gimbal.angles[:]
  m.separate();s=state();s['channel12']=0o1400
  m.step(.02,0o777777,s)
  self.assertEqual(m.descent_gimbal.angles,angle);self.assertTrue(m.descent_gimbal.inhibited)
 def test_unsupported_mass_properties_and_missing_engine_rejected(self):
  c=fixture();c['rigid_body']=propulsion()['rigid_body']
  with self.assertRaisesRegex(ValueError,'variable mass'):LunarEnvironment(c)
  c=fixture();c.pop('descent_engine')
  with self.assertRaisesRegex(ValueError,'requires a descent-engine'):LunarEnvironment(c)
 def test_invalid_stage_flag_and_consumption_rejected(self):
  c=fixture()['attached_stage'];c['carries_descent_engine']=1
  with self.assertRaises(ValueError):AttachedStage(c)
  c['carries_descent_engine']=True;s=AttachedStage(c)
  for amount in (-1,3,float('nan'),True):
   with self.assertRaises(ValueError):s.consume(amount)
   self.assertEqual(s.fuel,2);self.assertEqual(s.mass,502)
 def test_failed_nonrigid_release_is_atomic(self):
  from unittest.mock import patch
  m=LunarEnvironment(fixture(0))
  before=copy.deepcopy(m.snapshot())
  with patch('lunar_environment.ReleasedStage',side_effect=ValueError('invalid release product')):
   with self.assertRaises(ValueError):m.separate()
  self.assertEqual(m.snapshot(),before);self.assertFalse(m.stage.released)
 def test_repeat_separation_is_atomic(self):
  m=LunarEnvironment(fixture(0));m.separate();before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):m.separate()
  self.assertEqual(m.snapshot(),before)

if __name__=='__main__':unittest.main()
