import copy
import math
import unittest
from rigid_body import RigidBody,physical_inertia
from mass_properties import MassProperties
from lunar_environment import LunarEnvironment
from test_propulsion_separation import fixture,state
from test_ascent_engine import engine_config

def diag(v):return [[v if i==j else 0. for j in range(3)] for i in range(3)]
def config():
 c=fixture()
 c['body_rate_rad_s']=[.01,.02,.03]
 c['ascent_engine']=engine_config()
 c['attached_stage']['rigid_separation']=dict(retained_inertia_kg_m2=diag(1100),released_inertia_kg_m2=diag(504),com_separation_body_m=[0,0,0],application_point_body_m=[0,0,0],provenance='synthetic test')
 c['rigid_body']=dict(inertia_kg_m2=diag(1604),external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance='synthetic test')
 c['mass_properties']=dict(retained_dry_inertia_kg_m2=diag(1000),main_fuel_inertia_per_kg_m2=diag(10),rcs_fuel_inertia_per_kg_m2=diag(1),stage_dry_inertia_kg_m2=diag(500),stage_fuel_inertia_per_kg_m2=diag(2),provenance='synthetic fixed COM test')
 return c

class MassFlowTests(unittest.TestCase):
 def test_isotropic_outflow_does_not_spin_up(self):
  b=RigidBody(diag(100),[1,0,0,0],[.1,.2,.3])
  before=b.snapshot()['angular_momentum_inertial_kg_m2_s']
  b.step_mass_flow(.02,[0,0,0],diag(90))
  self.assertEqual(b.rate,[.1,.2,.3])
  after=b.snapshot()['angular_momentum_inertial_kg_m2_s']
  for x,y,z in zip(before,after,b.last_outflow_angular_momentum):self.assertAlmostEqual(x,y+z,places=10)
 def test_torque_matches_variable_inertia_integral(self):
  b=RigidBody(diag(100),[1,0,0,0],[0,0,0])
  for n in range(100):b.step_mass_flow(.01,[0,0,2],diag(100-(n+1)*.1))
  self.assertAlmostEqual(b.rate[2],.2*math.log(100/90),places=12)
 def test_asymmetric_export_conserves_total_momentum(self):
  b=RigidBody([[100,2,0],[2,110,1],[0,1,120]],[1,0,0,0],[.1,.2,.3])
  before=b.snapshot()['angular_momentum_inertial_kg_m2_s'];export=[0,0,0]
  for n in range(100):
   end=[[b.inertia[i][j]-(.01 if i==j else 0) for j in range(3)] for i in range(3)]
   b.step_mass_flow(.01,[0,0,0],end)
   export=[x+y for x,y in zip(export,b.last_outflow_angular_momentum)]
  for x,y,z in zip(before,b.snapshot()['angular_momentum_inertial_kg_m2_s'],export):self.assertAlmostEqual(x,y+z,places=9)
 def test_rejects_gain_and_impossible_removed_tensor_atomically(self):
  b=RigidBody(diag(100),[1,0,0,0],[0,0,0]);before=copy.deepcopy(b.__dict__)
  for end in (diag(101),[[90,0,0],[0,99,0],[0,0,99]]):
   with self.assertRaises(ValueError):b.step_mass_flow(.01,[0,0,0],end)
   self.assertEqual(before,b.__dict__)
 def test_physical_tensor(self):
  self.assertEqual(physical_inertia(diag(0),True),diag(0))
  with self.assertRaises(ValueError):physical_inertia([[10,0,0],[0,1,0],[0,0,1]])
 def test_initial_mismatch_and_moving_com_rejected(self):
  c=config();c['rigid_body']['inertia_kg_m2']=diag(1605)
  with self.assertRaisesRegex(ValueError,'Initial inertia'):LunarEnvironment(c)
  c=config();c['attached_stage']['rigid_separation']['com_separation_body_m']=[0,0,1]
  with self.assertRaisesRegex(ValueError,'coincident'):LunarEnvironment(c)
 def test_descent_burn_release_and_ascent_rotation(self):
  e=LunarEnvironment(config())
  for _ in range(100):e.step(.02,0,state(True))
  self.assertLess(e.stage.fuel,2)
  self.assertAlmostEqual(e.rigid.inertia[0][0],1600+2*e.stage.fuel)
  for _ in range(200):e.step(.02,0,state(False))
  e.separate()
  self.assertAlmostEqual(e.rigid.inertia[0][0],1100)
  e.step(.02,0,state(False))
  for _ in range(100):e.step(.02,0,state(True))
  self.assertLess(e.fuel,10)
  self.assertAlmostEqual(e.rigid.inertia[0][0],1000+10*e.fuel)
  for x,y in zip(e.rate,[.01,.02,.03]):self.assertAlmostEqual(x,y,places=12)

if __name__=='__main__':unittest.main()
