import copy,math,unittest
from landing_gear import LandingGear
from lunar_environment import LunarEnvironment,RADIUS,MU
from test_mass_properties import config as mass_config

def gear(owner='retained'):
 return dict(feet_body_m=[[-2,-2,-3],[-2,2,-3],[2,-2,-3],[2,2,-3]],stiffness_n_m=10000,damping_n_s_m=1500,friction_coefficient=.5,friction_transition_m_s=.1,maximum_stroke_m=1,surface_rotation_rad_s=[0,0,0],owner=owner,provenance='Synthetic software check, not Apollo landing gear calibration')
def vehicle(dt=.02):
 return LunarEnvironment(dict(altitude_m=3.3,vertical_m_s=-.1,dry_mass_kg=2500,fuel_kg=0,rigid_body=dict(inertia_kg_m2=[[5000,0,0],[0,5000,0],[0,0,5000]],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance='synthetic'),landing_gear=gear()))

class GearTests(unittest.TestCase):
 def test_free_flight_has_no_contact(self):
  g=LandingGear(gear());r=g.forces([0,0,RADIUS+10],[0,0,-1],[1,0,0,0],[0,0,0],RADIUS,.02,2500)
  self.assertEqual(r['force_body_n'],[0,0,0])
 def test_symmetric_contact_supports_without_torque(self):
  g=LandingGear(gear());r=g.forces([0,0,RADIUS+2.9],[0,0,0],[1,0,0,0],[0,0,0],RADIUS,.02,2500)
  self.assertAlmostEqual(r['force_body_n'][2],4000,delta=.1)
  self.assertTrue(all(abs(x)<1e-8 for x in r['torque_body_nm']))
 def test_friction_opposes_slip(self):
  g=LandingGear(gear());r=g.forces([0,0,RADIUS+2.9],[1,0,0],[1,0,0,0],[0,0,0],RADIUS,.02,2500)
  self.assertLess(r['force_body_n'][0],0)
  self.assertAlmostEqual(-r['force_body_n'][0]/r['force_body_n'][2],.5,places=4)
 def test_overstroke_and_unstable_slice_rejected(self):
  g=LandingGear(gear())
  for altitude,dt in [(1,.02),(2.9,1)]:
   with self.assertRaises(ValueError):g.forces([0,0,RADIUS+altitude],[0,0,0],[1,0,0,0],[0,0,0],RADIUS,dt,2500)
  self.assertIsNone(g.last)
 def test_landing_settles_and_accelerometers_sense_support(self):
  e=vehicle()
  for _ in range(1000):e.step(.02,0)
  self.assertLess(abs(e.velocity[2]),.002)
  weight=2500*MU/math.hypot(*e.position)**2
  self.assertAlmostEqual(e.landing_gear.last['force_body_n'][2],weight,delta=2)
  self.assertGreater(e.pipa[2].total,1000)
  self.assertGreater(e.snapshot()['altitude_m'],2)
 def test_step_refinement(self):
  results=[]
  for dt in (.02,.01):
   e=vehicle()
   for _ in range(round(10/dt)):e.step(dt,0)
   results.append((e.position[2],e.velocity[2]))
  self.assertAlmostEqual(results[0][0],results[1][0],delta=.001)
  self.assertAlmostEqual(results[0][1],results[1][1],delta=.002)
 def test_stage_release_disconnects_gear(self):
  c=mass_config();c['landing_gear']=gear('attached_stage');e=LunarEnvironment(c)
  e.separate()
  self.assertFalse(e.landing_gear.attached)
  e.step(.02,0,dict(channel30=0,channel11=0,channel12=0,channel32=0o77777,throttle=dict(positive=0,negative=0,zero=0)))
  self.assertEqual(e.landing_gear.forces(e.position,e.velocity,e.attitude,e.rate,RADIUS,.02,e.dry)['force_body_n'],[0,0,0])
 def test_retained_feet_keep_world_positions_after_separation(self):
  from test_rigid_body import fixture
  from reference_frames import rotate
  c=fixture();c['landing_gear']=gear();e=LunarEnvironment(c)
  before=[[a+b for a,b in zip(e.position,rotate(e.attitude,f))] for f in e.landing_gear.feet]
  e.separate()
  after=[[a+b for a,b in zip(e.position,rotate(e.attitude,f))] for f in e.landing_gear.feet]
  for a,b in zip(before,after):
   for x,y in zip(a,b):self.assertAlmostEqual(x,y,places=8)
 def test_gear_and_radar_share_ground_rotation(self):
  c=vehicle().config.copy();c['landing_gear']=gear()
  c['landing_gear']['surface_rotation_rad_s']=[0,0,.0001]
  e=LunarEnvironment(c)
  self.assertEqual(e.radar.surface_rotation,e.landing_gear.rotation)
  c['radar']={'surface_rotation_rad_s':[0,0,0]}
  with self.assertRaisesRegex(ValueError,'same surface rotation'):LunarEnvironment(c)
 def test_top_level_rotation_is_delivered_to_radar(self):
  e=LunarEnvironment({'surface_rotation_rad_s':[0,0,.0001]})
  self.assertEqual(e.radar.surface_rotation,[0,0,.0001])
  with self.assertRaisesRegex(ValueError,'same surface rotation'):
   LunarEnvironment({'surface_rotation_rad_s':[0,0,.0001],'radar':{'surface_rotation_rad_s':[0,0,0]}})
 def test_config_requires_physical_owner(self):
  c=gear();c['provenance']=''
  with self.assertRaises(ValueError):LandingGear(c)
  with self.assertRaisesRegex(ValueError,'rigid'):LunarEnvironment(dict(landing_gear=gear()))
if __name__=='__main__':unittest.main()
