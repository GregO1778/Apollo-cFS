import unittest,math,json
from pathlib import Path
from escape_deployed_vehicle import DeployedVehicle,rolled_configuration,figure5_configuration
from saturn_checkpoint_budget import assemble

class Coupling(unittest.TestCase):
 def setUp(self):
  p=Path(__file__).resolve().parents[3]/'work/package2-20261114/d4280-whole-vehicle/configuration.json'
  self.c=rolled_configuration(figure5_configuration(json.loads(p.read_bytes())['escape']['whole_vehicle_deployed']))
  self.m=DeployedVehicle(self.c)
 def test_traces_and_reflection(self):
  for k,rows in self.c['rolled_static'].items():
   for angle,*ref in rows:
    if angle<10:continue
    a=math.radians(angle)
    b=math.radians(int(k))
    for sign in (-1,1):
     f,t,_=self.m.coefficients([math.cos(a),sign*math.sin(a)*math.sin(b),math.sin(a)*math.cos(b)],.5)
     for j,(v,u) in enumerate(zip(f+t,ref)):
      self.assertAlmostEqual(v,u*(sign if j in (1,3,5) else 1),10)
 def test_no_change_on_pitch_plane(self):
  for a in range(360):
   v=[math.cos(a),0,math.sin(a)]
   self.assertEqual(self.m.coefficients(v,.5),self.m.axial_extension(v,.5))
 def test_gap(self):
  self.c['rolled_static']['60'].pop()
  with self.assertRaises(ValueError):DeployedVehicle(self.c)
 def test_pair_tensor(self):
  geom={k:dict(center_body_m=[v,0,0],inertia_per_kg_m2=[[0]*3 for _ in range(3)]) for k,v in [('a',1),('b',-1)]}
  m,c,I=assemble(dict(a=2,b=2),geom)
  self.assertEqual((m,c,I[1][1],I[0][0]),(4,[0,0,0],4,0))
  with self.assertRaises(ValueError):assemble(dict(a=-1),geom)
