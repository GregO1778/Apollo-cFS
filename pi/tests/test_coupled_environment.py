import math,unittest
from escape_deployed_vehicle import lateral_increment
from as512_environment_audit import gradient
from gravity_field import GravityField

class Lateral(unittest.TestCase):
 def setUp(self):
  self.s=[dict(normal_body=[0,1,0],lever_body_m=[8,0,z],drag_area_m2=.25,
               normal_force_model='linear_normal_flow') for z in (2,-2)]
 def load(self,p,q,r,shift=(0,0,0)):
  return lateral_increment([100,0,0],1,[p,q,r],shift,self.s)
 def test_pitch_preserved(self):
  self.assertEqual(self.load(0,1,0),(0,(0,0)))
 def test_roll_symmetry(self):
  self.assertEqual(self.load(1,0,0),(0,(-100,0)))
 def test_yaw_about_shifted_center(self):
  self.assertEqual(self.load(0,0,1,[1,0,0]),(-175,(0,-1225)))
 def test_dissipation(self):
  for p in (-1,0,1):
   for r in (-.5,0,.5):
    y,(a,b)=self.load(p,2,r,[.5,0,.3])
    self.assertAlmostEqual(a*p+b*r,-12.5*sum((7.5*r-p*(z-.3))**2 for z in (-2,2)))
 def test_wrong_axis(self):
  self.s[0]['normal_body']=[1,0,0]
  with self.assertRaises(ValueError):self.load(1,0,0)
 def test_gradient(self):
  g=dict(axis_inertial=[0,0,1],reference_radius_m=6378000,j2=.001,j3=-2e-6,j4=-1e-6,
         provenance='test',gravity_gradient_torque=False)
  field=GravityField(3.986e14,6378000,g)
  for p in ([0,0,6800000],[6100000,1300000,-2400000]):
   self.assertLess(math.dist(field.acceleration(p),gradient(p,3.986e14,g,1e-5)),1e-12)
