import math,unittest
from csm_source_mass_fit import nominal,tensor,EMPTY_MASS,FULL_MASS,BREAK_MASS
from csm_mass_properties import return_vehicle
from csm_rcs_vehicle import CsmRcsVehicle

class ReturnMassTests(unittest.TestCase):
 def test_published_upper_branch_and_continuous_break(self):
  n=nominal(BREAK_MASS+1000.)
  for actual,expected in zip(n['inertia'],(26985.,89059.6,89059.6)):self.assertAlmostEqual(actual,expected,places=8)
  self.assertAlmostEqual(n['iavg_over_tlx'],.3194377)
  for offset in (-1e-8,0,1e-8):
   self.assertAlmostEqual(nominal(BREAK_MASS+offset)['inertia'][1],87450.,places=6)
 def test_tiny_rcs_valve_tail_has_physical_material_inertia(self):
  p=CsmRcsVehicle(return_vehicle());p.words[5]=1
  for _ in range(10):p.step(.02)
  p.words[5]=0
  for _ in range(200):p.step(.02)
  self.assertIsNone(p.fault);self.assertGreater(p.rcs.burned,0)
 def test_sub_ulp_flow_and_crossed_break_keep_physical_material(self):
  from csm_source_mass_fit import removed_material
  from rigid_body import physical_inertia
  tiny=removed_material(9000.,0.,1e-14);physical_inertia(tiny,allow_zero=True)
  self.assertGreater(tiny[0][0],0)
  crossed=removed_material(BREAK_MASS-EMPTY_MASS+1.,2.,0.)
  self.assertAlmostEqual(crossed[1][1],1.6096+7.77177,places=9)
  self.assertAlmostEqual(crossed[0][0],3.08)
 def test_load_is_finite_and_mass_is_conserved(self):
  p=CsmRcsVehicle(return_vehicle());start=p.snapshot();p.words[0o11]=0o10000
  for _ in range(100):p.step(.02)
  end=p.snapshot();self.assertGreater(end['sps']['burned_kg'],0)
  self.assertAlmostEqual(start['mass_kg']-end['mass_kg'],end['sps']['burned_kg']+end['rcs']['burned_kg'],places=8)
  self.assertEqual(p.body.inertia,tensor(p.sps.mass,p.rcs.fuel,600.))
 def test_real_burn_crosses_break_without_inertia_jump_or_rate_impulse(self):
  c=return_vehicle(BREAK_MASS-EMPTY_MASS+.01);c['sps']['location_body_m']=[0.,0.,0.];c['body_rate_rad_s']=[.01,0.,0.]
  p=CsmRcsVehicle(c);p.words[0o11]=0o10000
  for _ in range(20):p.step(.02)
  self.assertLess(EMPTY_MASS+p.sps.mass,BREAK_MASS)
  self.assertAlmostEqual(p.body.rate[0],.01,places=10)
  self.assertEqual(p.body.inertia,tensor(p.sps.mass,p.rcs.fuel,600.));self.assertIsNone(p.fault)
 def test_return_load_passes_into_real_cm_sm_release(self):
  from csm_separation import CsmSeparation
  from cm_entry_configuration import configuration
  c=return_vehicle();cm=configuration()
  for key in ('mu_m3_s2','radius_m','gravity','position_m','velocity_m_s'):c[key]=cm[key]
  p=CsmRcsVehicle(c);sequence=CsmSeparation(cm,distance_m=3.,delay_s=.05,impulse_n_s=300.,provenance='Explicit return-load separation estimate')
  sequence.command(p)
  for _ in range(3):p.step(.02)
  before=p.snapshot();retained=sequence.finish(p);mechanics=sequence.record['mechanics']
  self.assertAlmostEqual(retained.snapshot()['mass_kg']+sequence.released.mass,before['mass_kg'],places=9)
  self.assertEqual(retained.seconds,p.seconds);self.assertNotIn('source_mass_fit',retained.config)
  for key in ('linear_momentum','angular_momentum_about_original_com'):
   for a,b in zip(mechanics[key+'_before'],mechanics[key+'_after']):self.assertAlmostEqual(a,b,delta=max(1e-6,abs(a)*1e-12))
 def test_inventory_and_configuration_errors_rejected(self):
  for mass in (-1,0,True,float('nan'),FULL_MASS-EMPTY_MASS+1):
   with self.assertRaises(ValueError):return_vehicle(mass)
  for args in ((-1,600,600),(0,601,600),(0,float('nan'),600)):
   with self.assertRaises(ValueError):tensor(*args)
  for change in ({'source_mass_fit':'unknown'},{'dry_mass_kg':1}):
   c=return_vehicle();c.update(change)
   with self.assertRaises(ValueError):CsmRcsVehicle(c)
 def test_rcs_use_is_separate_from_source_sps_fit(self):
  before=tensor(9000,600,600);after=tensor(9000,500,600)
  for i,slope in enumerate((1.54,7.77177,7.77177)):
   self.assertAlmostEqual(before[i][i]-after[i][i],100*slope,places=8)
if __name__=='__main__':unittest.main()
