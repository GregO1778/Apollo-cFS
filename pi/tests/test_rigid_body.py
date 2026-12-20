import copy
import math
import unittest
from rigid_body import RigidBody,assembly_inertia,separate
from lunar_environment import LunarEnvironment

def diagonal(x,y,z):return [[x,0,0],[0,y,0],[0,0,z]]
def fixture():
 retained=diagonal(3000,4000,5000);released=diagonal(500,600,700)
 return dict(dry_mass_kg=2500,fuel_kg=0,body_rate_rad_s=[.01,.02,.03],rigid_body=dict(inertia_kg_m2=assembly_inertia(2500,500,retained,released,[0,0,-2]),external_body_torque_nm=[1,2,3],thrust_lever_body_m=[.2,0,0],provenance='Synthetic conservation fixture; not Apollo calibration'),attached_stage=dict(name='Synthetic released body',dry_mass_kg=500,fuel_kg=0,separation_impulse_body_n_s=[30,10,20],carries_landing_radar=True,rigid_separation=dict(retained_inertia_kg_m2=retained,released_inertia_kg_m2=released,com_separation_body_m=[0,0,-2],application_point_body_m=[.3,.2,-.5],provenance='Synthetic geometry')))

class RigidBodyTests(unittest.TestCase):
 def assertVector(self,a,b,tol=1e-8):
  for x,y in zip(a,b):self.assertAlmostEqual(x,y,delta=tol)
 def test_spherical_constant_torque_matches_analytic_rotation(self):
  b=RigidBody(diagonal(2,2,2),[1,0,0,0],[0,0,0])
  for _ in range(500):b.step(.02,[0,0,.1])
  self.assertVector(b.rate,[0,0,.5])
  self.assertVector(b.attitude,[math.cos(1.25),0,0,math.sin(1.25)])
 def test_asymmetric_free_rotation_conserves_inertial_momentum_and_energy(self):
  b=RigidBody([[4,.2,.1],[.2,5,.3],[.1,.3,6]],[1,0,0,0],[.1,.2,.3]);before=b.snapshot()
  for _ in range(2000):b.step(.02,[0,0,0])
  after=b.snapshot()
  self.assertVector(after['angular_momentum_inertial_kg_m2_s'],before['angular_momentum_inertial_kg_m2_s'],1e-8)
  self.assertAlmostEqual(after['rotational_energy_j'],before['rotational_energy_j'],delta=1e-9)
 def test_off_diagonal_inertia_acceleration(self):
  b=RigidBody([[2,1,0],[1,2,0],[0,0,2]],[1,0,0,0],[0,0,0])
  self.assertVector(b.acceleration([0,0,0],[1,0,0]),[2/3,-1/3,0])
 def test_invalid_inputs_leave_state_unchanged(self):
  for inertia in (diagonal(0,1,1),diagonal(-1,1,1),[[2,1,0],[0,2,0],[0,0,2]],diagonal(float('nan'),1,1)):
   with self.assertRaises(ValueError):RigidBody(inertia,[1,0,0,0],[0,0,0])
  b=RigidBody(diagonal(2,2,2),[1,0,0,0],[0,0,0]);before=b.snapshot()
  for dt in (0,-1,.03,True,float('nan')):
   with self.assertRaises(ValueError):b.step(dt,[0,0,0])
   self.assertEqual(b.snapshot(),before)
 def test_off_center_separation_conserves_linear_and_angular_momentum(self):
  r=separate(5,3,diagonal(2,3,4),diagonal(1,2,2),[1,2,3],[.2,-.4,.1],[3,-2,1],[1e6,2e6,3e6],[100,-50,20],[math.sqrt(.5),0,math.sqrt(.5),0],[.1,.2,.3])
  self.assertVector(r['linear_momentum_before'],r['linear_momentum_after'])
  self.assertVector(r['angular_momentum_about_original_com_before'],r['angular_momentum_about_original_com_after'])
  self.assertNotEqual(r['retained']['body_rate_rad_s'],r['released']['body_rate_rad_s'])
 def test_rotation_only_separation_has_offset_velocities(self):
  r=separate(5,5,diagonal(2,2,2),diagonal(2,2,2),[2,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,0],[1,0,0,0],[0,0,1])
  self.assertVector(r['retained']['velocity_m_s'],[0,-1,0]);self.assertVector(r['released']['velocity_m_s'],[0,1,0])
 def test_vehicle_release_updates_inertia_lever_sensors_and_radar_once(self):
  m=LunarEnvironment(fixture());m.separate()
  self.assertEqual(m.rigid.inertia,diagonal(3000,4000,5000));self.assertVector(m.thrust_lever,[.2,0,-1/3])
  self.assertFalse(m.radar.landing_available)
  self.assertVector(m.pending_pipa_dv,[.012,.004,.008])
  before=m.released_body.rigid.attitude[:];m.step(.02,0o777777)
  self.assertNotEqual(m.released_body.rigid.attitude,before);self.assertEqual(m.pending_pipa_dv,[0,0,0])
  with self.assertRaises(ValueError):m.separate()
 def test_incompatible_inertia_release_is_atomic(self):
  c=fixture();c['rigid_body']['inertia_kg_m2']=diagonal(1,1,1);m=LunarEnvironment(c);before=copy.deepcopy(m.snapshot())
  with self.assertRaisesRegex(ValueError,'Assembly inertia'):m.separate()
  self.assertEqual(m.snapshot(),before)
 def test_rigid_attachment_needs_geometry(self):
  c=fixture();del c['attached_stage']['rigid_separation']
  with self.assertRaisesRegex(ValueError,'component inertias'):LunarEnvironment(c)
 def test_engine_offset_drives_rotation_and_changes_thrust_direction(self):
  c=fixture();del c['attached_stage'];c.update(armed=True,fuel_kg=20,body_rate_rad_s=[0,0,0]);c['rigid_body']['external_body_torque_nm']=[0,0,0]
  m=LunarEnvironment(c)
  for _ in range(10):m.step(.02,0o777777 & ~0o2000)
  self.assertLess(m.rate[1],0);self.assertLess(m.velocity[0],0);self.assertLess(m.fuel,20)

class MaterialTensorTests(unittest.TestCase):
 def test_tiny_isotropic_outflow_survives_large_tensor_subtraction(self):
  b=RigidBody(diagonal(20000,60000,60000),[1,0,0,0],[.1,0,0])
  tiny=2e-12;end=diagonal(20000-tiny,60000-tiny,60000-tiny)
  b.step_mass_flow(.02,[0,0,0],end,removed_inertia=diagonal(tiny,tiny,tiny))
  self.assertAlmostEqual(b.rate[0],.1)
  self.assertAlmostEqual(b.last_outflow_angular_momentum[0],tiny*.1,delta=1e-25)
 def test_inconsistent_or_nonphysical_supplied_loss_is_rejected(self):
  for loss in (diagonal(1,1,1),diagonal(3,1,1)):
   b=RigidBody(diagonal(20000,60000,60000),[1,0,0,0],[0,0,0]);before=b.snapshot()
   with self.assertRaises(ValueError):b.step_mass_flow(.02,[0,0,0],b.inertia,removed_inertia=loss)
   self.assertEqual(before,b.snapshot())

if __name__=='__main__':unittest.main()
