from pathlib import Path
import sys,json,math,copy,unittest
from types import SimpleNamespace as NS
w=Path(__file__).resolve().parents[3]/'work/package2-20261114/d4280-whole-vehicle'
from escape_deployed_vehicle import DeployedVehicle,lookup
class Tests(unittest.TestCase):
 def setUp(self):
  self.c=json.loads((w/'configuration.json').read_text(encoding='utf-8'))['escape']['whole_vehicle_deployed'];self.m=DeployedVehicle(self.c)
 def test_signed_planar_samples_reproduce_source(self):
  for a,cn,ca,cm in self.c['rows']:
   v=[math.cos(math.radians(a)),0,math.sin(math.radians(a))];f,t,_=self.m.coefficients(v)
   for x,y in zip(f,[-ca,0,-cn]):self.assertAlmostEqual(x,y,12)
   self.assertAlmostEqual(t[1],cm,12)
 def test_source_damping_is_not_clamped(self):
  self.assertGreater(lookup(self.c['rate_rows'],170)[0],0)
  self.assertLess(lookup(self.c['rate_rows'],220)[0],0)
 def test_reference_transfer(self):
  b=NS(seconds=0.,position=[0,0,0],velocity=[50,0,20],rigid=NS(attitude=[1,0,0,0],rate=[0,0,0]));a=NS(air_state=lambda p,v:(1.2,v));f,t=self.m.wrench(b,a,[0,0,0],[]);g,u=self.m.wrench(b,a,[1,2,3],[])
  from rigid_body import cross
  self.assertEqual(f,g)
  for x,y in zip([v-w for v,w in zip(t,u)],cross([1,2,3],f)):self.assertAlmostEqual(x,y,8)
 def test_zero_speed_finite(self):
  b=NS(seconds=0.,position=[0,0,0],velocity=[0,0,0],rigid=NS(attitude=[1,0,0,0],rate=[0,0,0]));a=NS(air_state=lambda p,v:(1.2,v));self.assertEqual(self.m.wrench(b,a,[0,0,0],[]),([0.,0.,0.],[0.,0.,0.]))
 def test_spin_dissipation(self):
  for rate in (-2.,-.1,.1,2.):
   b=NS(seconds=0.,position=[0,0,0],velocity=[-100,10,0],rigid=NS(attitude=[1,0,0,0],rate=[rate,0,0]));a=NS(air_state=lambda p,v:(1.2,v))
   surfaces=[dict(normal_body=[0,1,0],lever_body_m=[7,0,z],drag_area_m2=.25,normal_force_model='linear_normal_flow') for z in (-2,2)]
   self.m.wrench(b,a,[0,0,0],surfaces);self.assertLessEqual(rate*self.m.last['rate_torque_body_nm'][0],0)
 def test_invalid_input_rejected(self):
  for field,value in [('diameter_m',float('nan')),('incidence_fraction',2),('reference_arm_body_m',[0,0,float('inf')]),('provenance','')]:
   c=copy.deepcopy(self.c);c[field]=value
   with self.assertRaises(ValueError):DeployedVehicle(c)
  c=copy.deepcopy(self.c);c['rows'][-1][1]+=.1
  with self.assertRaises(ValueError):DeployedVehicle(c)
 def test_periodic_lookup(self):
  self.assertEqual(lookup(self.c['rows'],-10),lookup(self.c['rows'],350));self.assertEqual(lookup(self.c['rows'],0),lookup(self.c['rows'],360))
if __name__=='__main__':unittest.main()

class ContinuousRates(Tests):
 def setUp(self):
  super().setUp()
  self.c['continuous_rate_extension']=True
  self.m=DeployedVehicle(self.c)
 def test_measured_pitch_rates(self):
  for a,k in self.c['rate_rows']:
   v=[math.cos(math.radians(a)),0,math.sin(math.radians(a))]
   self.assertAlmostEqual(self.m.rate_coefficients(v,min(a,360-a),a)[0],k)
 def test_lateral_limit(self):
  for z in (-1e-10,0.,1e-10):
   p,y=self.m.rate_coefficients([0.,1.,z],90.,math.degrees(math.atan2(z,0.)))
   self.assertAlmostEqual(p,y)


class FigureFive(unittest.TestCase):
 def setUp(self):
  from escape_deployed_vehicle import low_mach_configuration
  self.base=json.loads((w/'configuration.json').read_text(encoding='utf-8'))['escape']['whole_vehicle_deployed']
  self.model=DeployedVehicle(low_mach_configuration(self.base))

 def test_scales(self):
  cn,ca,cm=self.model.static(0,.5)
  self.assertAlmostEqual(cm,(1356-1318)/133,places=6)
  self.assertAlmostEqual(cn,-7/126,places=6)
  self.assertAlmostEqual(ca,82/126.5,places=6)
  self.assertEqual(self.base['rate_rows'],self.model.config['rate_rows'])
  self.assertNotIn('low_mach_rows',self.base)

 def test_bracketing(self):
  for angle in range(0,361,5):
   cold=self.model.static(angle,.25)
   warm=self.model.static(angle,.5)
   self.assertEqual(cold,self.model.static(angle,.1))
   self.assertEqual(warm,self.model.static(angle,.7))
   for a,b,x in zip(cold,warm,self.model.static(angle,.375)):
    self.assertAlmostEqual(x,(a+b)/2)
  for angle in range(190,321):
   self.assertEqual(self.model.static(angle,.25),self.model.static(angle,.5))

 def test_invalid_mach_and_duplicate_knots(self):
  for v in (None,True,-1,float('nan')):
   with self.assertRaises(ValueError):self.model.static(0,v)
  c=copy.deepcopy(self.model.config)
  c['low_mach_rows'][1][0]=0
  with self.assertRaises(ValueError):DeployedVehicle(c)
