import math,unittest
from cm_rendezvous_navigation import predict
from cm_synthetic_ephemeris import gravity
from kepler_reference import propagate
class GroundPredictionTests(unittest.TestCase):
 def test_circle_matches_independent_closed_form(self):
  mu=3.986032e14;re=6378166.;r=6678166.;j2=gravity()['j2']
  effective=mu*(1+1.5*j2*(re/r)**2);v=[0,math.sqrt(effective/r),0]
  a=predict([r,0,0],v,400,mu,re,j2)
  b=propagate([r,0,0],v,400,effective)
  self.assertLess(math.dist(a['position_m'],b['position_m']),1e-6)
  self.assertLess(math.dist(a['velocity_m_s'],b['velocity_m_s']),1e-8)
 def test_inclined_reversibility_and_step_convergence(self):
  r=[6.7e6,2e5,3e5];v=[-100,6500,3000];mu=3.986032e14;re=6378166.;j2=gravity()['j2']
  a=predict(r,v,500,mu,re,j2);fine=predict(r,v,500,mu,re,j2,.25)
  self.assertLess(math.dist(a['position_m'],fine['position_m']),1e-6)
  back=predict(a['position_m'],[-x for x in a['velocity_m_s']],500,mu,re,j2)
  self.assertLess(math.dist(back['position_m'],r),1e-6)
  self.assertLess(math.dist(back['velocity_m_s'],[-x for x in v]),1e-8)
 def test_rejects_invalid_or_unbounded_prediction(self):
  for t in (-1,601,float('nan')):
   with self.assertRaises(ValueError):predict([7e6,0,0],[0,7500,0],t,4e14,6e6,.001)
  with self.assertRaises(ValueError):predict([1,0,0],[0,1,0],1,4e14,6e6,.001)
 def test_zero_time_preserves_input(self):
  r=[7e6,0,0];v=[0,7500,0];a=predict(r,v,0,4e14,6e6,.001)
  self.assertEqual(a,dict(position_m=r,velocity_m_s=v))
