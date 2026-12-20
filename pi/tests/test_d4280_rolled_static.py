import math,unittest
from d4280_rolled_static import coefficient,load
from aerodynamic_reference_wrench import transform_wrench
I=[[1,0,0],[0,1,0],[0,0,1]]

class RolledStaticTests(unittest.TestCase):
 def test_independent_axis_readings_include_stacked_baselines(self):
  # Separate readings in coefficient units from Figure 6, not pixel conversion.
  anchors=[('Cm',-30,0,.30),('Cm',-60,0,.29),
   ('CN',-30,90,.82),('CN',-60,90,.48),
   ('CA',-30,0,.64),('CA',-60,0,.64),
   ('CY',-30,90,-.50),('CY',-60,90,-.78),
   ('Cn',-30,90,-.20),('Cn',-60,90,-.18),
   ('Cl',-30,90,0.),('Cl',-60,90,-.01)]
  for name,phi,alpha,expected in anchors:
   with self.subTest(name=name,phi=phi):
    r=coefficient(name,mach=.5,canard_roll_deg=phi,alpha_deg=alpha)
    self.assertAlmostEqual(r['value'],expected,delta=.03)
    self.assertFalse(r['flight_model_qualified'])
    self.assertIsNone(r['total_physical_uncertainty_bound'])
 def test_complete_six_coefficients_for_both_reported_rolls(self):
  data=load();self.assertEqual(len(data['curves']),12)
  self.assertEqual(sum(len(x['rows']) for x in data['curves']),288)
 def test_interpolation_is_not_reported_as_measured(self):
  args=dict(mach=.5,canard_roll_deg=-30,alpha_deg=5)
  with self.assertRaises(ValueError):coefficient('Cm',**args)
  r=coefficient('Cm',**args,allow_trace_interpolation=True)
  self.assertEqual(r['classification'],'engineering_trace_interpolation')
  self.assertIsNone(r['interpolation_error_bound'])
  a=coefficient('Cm',mach=.5,canard_roll_deg=-30,alpha_deg=0)['value']
  b=coefficient('Cm',mach=.5,canard_roll_deg=-30,alpha_deg=10)['value']
  self.assertAlmostEqual(r['value'],(a+b)/2)
 def test_unmeasured_mach_roll_angle_and_dynamic_terms_not_invented(self):
  base=dict(mach=.5,canard_roll_deg=-30,alpha_deg=0)
  for change in ({'mach':.25},{'canard_roll_deg':0},{'canard_roll_deg':-45},{'alpha_deg':180},{'alpha_deg':360},{'alpha_deg':True}):
   with self.assertRaises(ValueError):coefficient('Cm',**dict(base,**change))
  self.assertFalse(coefficient('Cl',**base)['dynamic_roll_damping_supplied'])

class WrenchTests(unittest.TestCase):
 def test_reference_arm_direction(self):
  r=transform_wrench(force_source_n=[0,0,100],moment_source_nm=[0,2,0],reference_from_target_source_m=[2,0,0],source_to_target=I)
  self.assertEqual(r['moment_nm'],[0,-198,0])
 def test_rotation_and_translation_preserve_power(self):
  f=[3,4,5];m=[6,7,8];arm=[2,-1,3];omega=[.3,-.2,.4];v=[10,20,-5]
  cross=[omega[1]*arm[2]-omega[2]*arm[1],omega[2]*arm[0]-omega[0]*arm[2],omega[0]*arm[1]-omega[1]*arm[0]]
  source_power=sum(f[i]*(v[i]+cross[i])+m[i]*omega[i] for i in range(3))
  rot=[[0,-1,0],[1,0,0],[0,0,1]]
  out=transform_wrench(force_source_n=f,moment_source_nm=m,reference_from_target_source_m=arm,source_to_target=rot)
  velocity=[-v[1],v[0],v[2]];rate=[-omega[1],omega[0],omega[2]]
  target_power=sum(out['force_n'][i]*velocity[i]+out['moment_nm'][i]*rate[i] for i in range(3))
  self.assertAlmostEqual(source_power,target_power)
 def test_parallel_arm_does_not_change_moment(self):
  r=transform_wrench(force_source_n=[1,2,3],moment_source_nm=[4,5,6],reference_from_target_source_m=[2,4,6],source_to_target=I)
  self.assertEqual(r['moment_nm'],[4,5,6])
 def test_reflection_and_nonfinite_rejected(self):
  args=dict(force_source_n=[1,2,3],moment_source_nm=[0,0,0],reference_from_target_source_m=[0,0,0],source_to_target=I)
  for change in ({'source_to_target':[[1,0,0],[0,1,0],[0,0,-1]]},{'force_source_n':[float('nan'),0,0]},{'reference_from_target_source_m':[1,2]}):
   with self.assertRaises(ValueError):transform_wrench(**dict(args,**change))


class SourceCoefficientMappingTests(unittest.TestCase):
 def test_aft_cg_increases_pitching_moment_as_report_describes(self):
  from aerodynamic_reference_wrench import coefficient_wrench
  diameter=3.9116;q=100.;c=dict(CA=.5,CY=0.,CN=1.,Cl=0.,Cm=.2,Cn=0.)
  r=coefficient_wrench(coefficients=c,dynamic_pressure_pa=q,diameter_m=diameter,cg_from_apex_source_m=[-.104*diameter,0,0],source_to_vehicle=I)
  scale=q*math.pi*diameter**2/4
  self.assertAlmostEqual(r['moment_nm'][1]/(scale*diameter),.304)
  self.assertEqual(r['force_n'][0],-.5*scale);self.assertEqual(r['force_n'][2],-scale)
 def test_side_force_and_yaw_arm_have_consistent_signs(self):
  from aerodynamic_reference_wrench import coefficient_wrench
  c=dict(CA=0.,CY=-.5,CN=0.,Cl=0.,Cm=0.,Cn=0.)
  r=coefficient_wrench(coefficients=c,dynamic_pressure_pa=4/math.pi,diameter_m=1.,cg_from_apex_source_m=[-1,0,0],source_to_vehicle=I)
  self.assertEqual(r['force_n'],[0.,-.5,0.]);self.assertEqual(r['moment_nm'],[0.,0.,-.5])
 def test_source_to_vehicle_rotation_applied_once_to_all_components(self):
  from aerodynamic_reference_wrench import coefficient_wrench
  c=dict(CA=1.,CY=2.,CN=3.,Cl=4.,Cm=5.,Cn=6.)
  r=coefficient_wrench(coefficients=c,dynamic_pressure_pa=4/math.pi,diameter_m=1.,cg_from_apex_source_m=[0,0,0],source_to_vehicle=[[1,0,0],[0,0,-1],[0,1,0]])
  self.assertEqual(r['force_n'],[-1.,3.,2.]);self.assertEqual(r['moment_nm'],[4.,-6.,5.])

if __name__=='__main__':unittest.main()
