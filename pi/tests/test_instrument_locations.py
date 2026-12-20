import copy,math,unittest
from lunar_environment import LunarEnvironment,RADIUS,MU
from rigid_body import cross
from reference_frames import rotate
from test_rigid_body import fixture

def mounts(pipa,asa):return dict(pipa_body_m=pipa,asa_body_m=asa,provenance='Analytic test geometry, not Apollo calibration')
def integrated(meters):return [float(m.total*m.quantum+m.remainder*m.quantum) for m in meters]

class InstrumentTests(unittest.TestCase):
 def test_full_state_circular_orbit_preserves_energy(self):
  radius=RADIUS+100000;speed=math.sqrt(MU/radius)
  m=LunarEnvironment(dict(position_m=[radius,0,0],velocity_m_s=[0,speed,0],initial_state_basis='Analytic circular lunar orbit'))
  for _ in range(500):m.step(.02,0o777777)
  self.assertAlmostEqual(math.hypot(*m.position),radius,delta=1e-5)
  self.assertEqual([p.total for p in m.pipa],[0,0,0]);self.assertGreater(m.position[1],0)
 def test_initial_state_rejects_ambiguous_missing_and_invalid(self):
  base=dict(position_m=[RADIUS+10000,0,0],velocity_m_s=[0,1000,0],initial_state_basis='test')
  for extra in (dict(altitude_m=10000),dict(vertical_m_s=0),dict(position_m=[0,0,0]),dict(velocity_m_s=[0,4000,0]),dict(initial_state_basis='')):
   with self.assertRaises(ValueError):LunarEnvironment({**base,**extra})
  del base['velocity_m_s']
  with self.assertRaises(ValueError):LunarEnvironment(base)
 def test_centripetal_acceleration_reaches_sensor_pulses(self):
  m=LunarEnvironment(dict(body_rate_rad_s=[0,0,1],instrument_locations=mounts([1,0,0],[1,0,0])))
  m.step(.02,0o777777)
  dv=integrated(m.pipa)
  self.assertAlmostEqual(dv[0],-.02*math.cos(.01),delta=1e-7)
  self.assertAlmostEqual(dv[1],-.02*math.sin(.01),delta=1e-7)
  asa=[v-640*float(p.quantum) for v,p in zip(integrated(m.asa),m.asa)]
  self.assertAlmostEqual(asa[0],-.02,delta=1e-7);self.assertAlmostEqual(asa[1],0,delta=1e-7)
 def test_offset_gravity_gradient_has_correct_sign(self):
  m=LunarEnvironment(dict(instrument_locations=mounts([0,0,2],[0,0,0])))
  m.step(.02,0o777777);dv=integrated(m.pipa)
  self.assertLess(dv[2],0)
  r=RADIUS+10000
  self.assertAlmostEqual(dv[2],.02*(-MU/r**2+MU/(r+2)**2),delta=1e-12)
 def test_torque_tangential_acceleration(self):
  c=fixture();del c['attached_stage'];c['body_rate_rad_s']=[0,0,0]
  c['rigid_body']['inertia_kg_m2']=[[2,0,0],[0,2,0],[0,0,2]]
  c['rigid_body']['external_body_torque_nm']=[0,0,2];c['instrument_locations']=mounts([1,0,0],[1,0,0])
  m=LunarEnvironment(c);m.step(.02,0o777777)
  self.assertAlmostEqual(integrated(m.pipa)[1],.02,delta=1e-7)
 def test_release_preserves_mount_position_and_senses_spin_impulse(self):
  c=fixture();c['instrument_locations']=mounts([1,0,.4],[0,1,.3]);m=LunarEnvironment(c)
  p=m.position[:];w=m.rate[:];v=m.velocity[:];offset=m.instrument_offsets['pipa'][:]
  before_pos=[a+b for a,b in zip(p,rotate(m.attitude,offset))]
  before_velocity=[a+b for a,b in zip(v,rotate(m.attitude,cross(w,offset)))]
  m.separate()
  after_pos=[a+b for a,b in zip(m.position,rotate(m.attitude,m.instrument_offsets['pipa']))]
  after_velocity=[a+b for a,b in zip(m.velocity,rotate(m.attitude,cross(m.rate,m.instrument_offsets['pipa'])))]
  for a,b in zip(before_pos,after_pos):self.assertAlmostEqual(a,b,delta=1e-9)
  for measured,a,b in zip(m.pending_pipa_dv,after_velocity,before_velocity):self.assertAlmostEqual(measured,a-b,delta=1e-12)
  m.step(.02,0o777777);self.assertEqual(m.pending_pipa_dv,[0,0,0])
 def test_zero_mounts_match_legacy_coast(self):
  a=LunarEnvironment({});b=LunarEnvironment(dict(instrument_locations=mounts([0,0,0],[0,0,0])))
  for _ in range(10):self.assertEqual(a.step(.02,0o777777),b.step(.02,0o777777))
 def test_invalid_mounts_and_discontinuous_rotation_rejected(self):
  for config in (dict(instrument_locations=mounts([21,0,0],[0,0,0])),dict(instrument_locations=mounts([1,0,0],[0,0,0]),body_rate_start_s=1),dict(instrument_locations={})): 
   with self.assertRaises(ValueError):LunarEnvironment(config)

if __name__=='__main__':unittest.main()
