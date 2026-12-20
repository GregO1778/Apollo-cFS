import copy,math,unittest
from gravity_field import GravityField
from saturn_mission_gravity import configuration


class HigherHarmonicTests(unittest.TestCase):
 def setUp(self):
  self.c=configuration(True);self.c['axis_inertial']=[0,0,1]
  self.f=GravityField(3.986032e14,6378166.,self.c)
 def published_potential(self,p):
  r=math.hypot(*p);s=p[2]/r;t=6378165/r
  # Independent published polynomial U, CR-129008 printed p3-19.
  return -3.986032e14/r*(1+.00162345/3*t*t*(1-3*s*s)-.575e-5/5*t**3*(3-5*s*s)*s+.7875e-5/35*t**4*(3-30*s*s+35*s**4))
 def test_matches_published_potential_at_equator_poles_and_general_latitudes(self):
  self.assertAlmostEqual(self.c['j3'],-2.3e-6,places=15)
  self.assertAlmostEqual(self.c['j4'],-1.8e-6,places=15)
  for p in ([7e6,0,0],[0,0,7e6],[0,0,-7e6],[5e6,3e6,4e6]):
   self.assertAlmostEqual(self.f.potential(p),self.published_potential(p),delta=2e-8)
 def test_force_against_independent_potential_and_tidal_tensor(self):
  for p in ([5e6,3e6,4e6],[0,0,7e6]):
   h=10.;a=self.f.acceleration(p);g=self.f.gradient(p)
   for j in range(3):
    lo=p[:];hi=p[:];lo[j]-=h;hi[j]+=h
    self.assertAlmostEqual(a[j],-(self.published_potential(hi)-self.published_potential(lo))/(2*h),delta=2e-9)
    numerical=[(x-y)/(2*h) for x,y in zip(self.f.acceleration(hi),self.f.acceleration(lo))]
    for i in range(3):
     self.assertAlmostEqual(g[i][j],numerical[i],delta=2e-15)
     self.assertAlmostEqual(g[i][j],g[j][i],delta=1e-20)
   self.assertAlmostEqual(sum(g[i][i] for i in range(3)),0,delta=1e-20)
 def test_omitted_terms_preserve_existing_J2_results_exactly(self):
  c=configuration();a=GravityField(3.986032e14,6378166.,c)
  c.update(j3=0.,j4=0.);b=GravityField(3.986032e14,6378166.,c);p=[6e6,3e6,2e6]
  for name in ('potential','acceleration','gradient'):self.assertEqual(getattr(a,name)(p),getattr(b,name)(p))
 def test_invalid_coefficients_rejected(self):
  for value in (True,float('nan'),float('inf'),.2):
   for name in ('j3','j4'):
    c=copy.deepcopy(self.c);c[name]=value
    with self.assertRaises(ValueError):GravityField(3.986032e14,6378166,c)
