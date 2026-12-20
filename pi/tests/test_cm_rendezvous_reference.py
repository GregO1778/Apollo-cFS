import math, unittest
from csm_mass_properties import vehicle
from csm_rcs_vehicle import CsmRcsVehicle
from cm_synthetic_ephemeris import gravity
from kepler_reference import propagate
class RendezvousReferenceTests(unittest.TestCase):
 def test_unpowered_physical_j2_coast_matches_independent_circle(self):
  mu=3.986032e14;r=6678166.;re=6378166.;g=gravity()
  effective=mu*(1+1.5*g['j2']*(re/r)**2)
  initial=[r,0.,0.];velocity=[0.,math.sqrt(effective/r),0.]
  config=vehicle();config.update(position_m=initial,velocity_m_s=velocity,mu_m3_s2=mu,radius_m=re,gravity=g)
  plant=CsmRcsVehicle(config)
  for _ in range(60000):plant.step(.02)
  expected=propagate(initial,velocity,1200.,effective)
  self.assertLess(math.dist(plant.position,expected['position_m']),.1)
  self.assertLess(math.dist(plant.velocity,expected['velocity_m_s']),.001)
  self.assertEqual(plant.sps.burned,0)
  self.assertEqual(plant.rcs.burned,0)
  self.assertEqual(plant.navigation.pipa,[0,0,0])

