import unittest
from csm_mass_properties import vehicle,nominal,EMPTY_MASS,BREAK_MASS
from csm_rcs_vehicle import CsmRcsVehicle

class MassFitTests(unittest.TestCase):
 def test_breakpoint_and_material_flow_follow_published_fits(self):
  self.assertEqual(nominal(BREAK_MASS)['inertia'],[25445.,87450.,87450.])
  p=CsmRcsVehicle(vehicle());n=nominal(EMPTY_MASS+1800.)
  for i in range(3):self.assertAlmostEqual(p.body.inertia[i][i],n['inertia'][i],places=8)
  p.sps.fuel-=200.;p.sps.oxidizer-=400.
  n=nominal(EMPTY_MASS+1200.)
  for i in range(3):self.assertAlmostEqual(p.inertia(p.rcs.fuel)[i][i],n['inertia'][i],places=8)
 def test_outside_source_branch_rejected(self):
  for mass in (EMPTY_MASS-1,BREAK_MASS+1,float('nan'),True):
   with self.assertRaises(ValueError):nominal(mass)

if __name__=='__main__':unittest.main()
