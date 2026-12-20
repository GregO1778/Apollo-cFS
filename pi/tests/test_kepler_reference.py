import math
import unittest
from kepler_reference import propagate

class KeplerReferenceTests(unittest.TestCase):
 def test_circular_quarter_period(self):
  mu=3.986032e14;r=6678166.;v=math.sqrt(mu/r);period=2*math.pi*math.sqrt(r**3/mu)
  state=propagate([r,0,0],[0,0,v],period/4,mu)
  self.assertLess(math.dist(state['position_m'],[0,0,r]),1e-7)
  self.assertLess(math.dist(state['velocity_m_s'],[-v,0,0]),1e-9)
 def test_eccentric_half_period(self):
  mu=4.9e12;a=2.4e6;e=.23;r=a*(1-e);v=math.sqrt(mu*(2/r-1/a))
  state=propagate([r,0,0],[0,v,0],math.pi*math.sqrt(a**3/mu),mu)
  self.assertLess(math.dist(state['position_m'],[-a*(1+e),0,0]),1e-7)
  self.assertLess(math.dist(state['velocity_m_s'],[0,-v*(1-e)/(1+e),0]),1e-8)
 def test_arbitrary_state_reversibility_energy_and_period(self):
  mu=3.986032e14;r=[6.7e6,1e5,-2e5];v=[-100,6000,1500]
  state=propagate(r,v,1300,mu);back=propagate(state['position_m'],state['velocity_m_s'],-1300,mu)
  self.assertLess(math.dist(back['position_m'],r),1e-6)
  self.assertLess(math.dist(back['velocity_m_s'],v),1e-8)
  energy=lambda r,v:sum(x*x for x in v)/2-mu/math.hypot(*r)
  self.assertLess(abs(energy(r,v)-energy(state['position_m'],state['velocity_m_s'])),1e-6)
  a=-mu/(2*energy(r,v));period=2*math.pi*math.sqrt(a**3/mu)
  full=propagate(r,v,period*7,mu)
  self.assertLess(math.dist(full['position_m'],r),1e-6)
 def test_rejects_invalid_domain(self):
  for r,v,t,mu in [([0,0,0],[0,1,0],1,1),([1,0,0],[0,2,0],1,1),([1,0,0],[1,0,0],1,1),([1,0,0],[0,1,0],float('nan'),1),([1,0,0],[0,1,0],1,-1)]:
   with self.assertRaises(ValueError):propagate(r,v,t,mu)
