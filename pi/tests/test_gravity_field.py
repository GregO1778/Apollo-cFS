import copy
import math
import unittest
from gravity_field import GravityField
from lunar_environment import MU,RADIUS,LunarEnvironment
from rigid_body import cross,mv
from reference_frames import rotate,inverse
from moving_mass_acceptance import configuration

def cfg(j2=.002):return dict(j2=j2,reference_radius_m=RADIUS,axis_inertial=[0,0,1],gravity_gradient_torque=True,provenance='Synthetic analytic field')

class GravityFieldTests(unittest.TestCase):
 def assertVector(self,a,b,tol=1e-12):
  for x,y in zip(a,b):self.assertAlmostEqual(x,y,delta=tol)
 def test_equator_and_pole_closed_forms(self):
  f=GravityField(MU,RADIUS,cfg());r=RADIUS+10000;k=f.j2*(RADIUS/r)**2
  self.assertVector(f.acceleration([r,0,0]),[-MU/r**2*(1+1.5*k),0,0])
  self.assertVector(f.acceleration([0,0,r]),[0,0,-MU/r**2*(1-3*k)])
 def test_acceleration_is_negative_potential_gradient(self):
  f=GravityField(MU,RADIUS,cfg());p=[1000000,700000,1500000];h=10
  expected=[]
  for j in range(3):
   a=p[:];b=p[:];a[j]+=h;b[j]-=h
   expected.append(-(f.potential(a)-f.potential(b))/(2*h))
  self.assertVector(f.acceleration(p),expected,1e-10)
 def test_tidal_tensor_matches_acceleration_derivative_and_laplace(self):
  f=GravityField(MU,RADIUS,cfg());p=[1000000,700000,1500000];h=10;g=f.gradient(p)
  for j in range(3):
   a=p[:];b=p[:];a[j]+=h;b[j]-=h
   expected=[(x-y)/(2*h) for x,y in zip(f.acceleration(a),f.acceleration(b))]
   self.assertVector([row[j] for row in g],expected,2e-16)
   for i in range(3):self.assertAlmostEqual(g[i][j],g[j][i],delta=1e-20)
  self.assertAlmostEqual(sum(g[i][i] for i in range(3)),0,delta=1e-20)
 def test_central_torque_reduces_to_classic_three_mu_formula(self):
  f=GravityField(MU,RADIUS,cfg(0));p=[1000000,700000,1500000];q=[math.cos(.3),math.sin(.3),0,0]
  inertia=[[1000,10,3],[10,1500,5],[3,5,1800]];r=math.hypot(*p)
  n=rotate(inverse(q),[x/r for x in p])
  expected=[3*MU/r**3*x for x in cross(n,mv(inertia,n))]
  self.assertVector(f.torque(p,q,inertia),expected,1e-17)
 def test_rotated_axis_transforms_acceleration_covariantly(self):
  f=GravityField(MU,RADIUS,cfg());q=[math.cos(.3),math.sin(.3),0,0];p=[1000000,700000,1500000]
  c=cfg();c['axis_inertial']=rotate(q,[0,0,1]);g=GravityField(MU,RADIUS,c)
  self.assertVector(g.acceleration(rotate(q,p)),rotate(q,f.acceleration(p)))
 def test_isotropic_inertia_has_zero_tidal_torque(self):
  f=GravityField(MU,RADIUS,cfg())
  self.assertVector(f.torque([1000000,700000,1500000],[1,0,0,0],[[1000,0,0],[0,1000,0],[0,0,1000]]),[0,0,0],1e-17)
 def test_released_body_and_radar_share_configured_field(self):
  e=LunarEnvironment(configuration());e.separate()
  self.assertEqual(e.gravity.snapshot(),e.released_body.gravity.snapshot())
  self.assertEqual(e.gravity.snapshot(),e.radar.orbit.body.gravity.snapshot())
  from staging import ReleasedStage
  p=e.released_body.position;v=e.released_body.velocity
  other=ReleasedStage('comparison',1,p,v,0,MU,RADIUS,gravity=e.gravity)
  e.released_body.step(.02);other.step(.02)
  self.assertEqual(e.released_body.position,other.position);self.assertEqual(e.released_body.velocity,other.velocity)
 def test_sensor_free_fall_does_not_include_common_gravity(self):
  c=configuration();c['body_rate_rad_s']=[0,0,0];c['rigid_body']['external_body_torque_nm']=[0,0,0]
  c['instrument_locations']['pipa_body_m']=[0,0,0];c['instrument_locations']['asa_body_m']=[0,0,0]
  e=LunarEnvironment(c)
  from test_propulsion_separation import state
  signal=e.step(.02,0o777777,state(False))
  self.assertEqual(signal['pipa'],[0,0,0]);self.assertEqual(signal['asa'],[640,640,640])
  self.assertLess(e.velocity[2],0)
 def test_torque_cannot_be_silently_ignored_by_prescribed_rotation(self):
  with self.assertRaisesRegex(ValueError,'requires rigid'):LunarEnvironment(dict(gravity=cfg()))
  with self.assertRaisesRegex(ValueError,'configuration object'):LunarEnvironment(dict(gravity=None))
 def test_invalid_coefficient_axis_and_torque_selection_rejected(self):
  for key,value in [('j2',True),('j2',math.nan),('j2',.2),('reference_radius_m',0),('axis_inertial',[0,0,2]),('gravity_gradient_torque',1),('provenance','')]:
   c=cfg();c[key]=value
   with self.assertRaises(ValueError):GravityField(MU,RADIUS,c)

if __name__=='__main__':unittest.main()
