import unittest
from d4280_pitch_damping import derivative,load
class PitchDampingTests(unittest.TestCase):
 def test_destabilizing_sign_is_preserved_for_all_three_mach_curves(self):
  for mach in (.5,.7,.8):
   with self.subTest(mach=mach):
    unstable=derivative(mach=mach,alpha_deg=165)
    stable=derivative(mach=mach,alpha_deg=220)
    self.assertTrue(unstable['negative_damping']);self.assertGreater(unstable['combined_pitch_derivative_per_rad'],0)
    self.assertFalse(stable['negative_damping']);self.assertLess(stable['combined_pitch_derivative_per_rad'],0)
 def test_independent_plot_peak_and_trough_ranges(self):
  # Separately read coefficient ranges from Figure 16(a), accounting for zeros.
  for mach,angle,low,high in [(.5,170,2.5,3.5),(.5,220,-9.2,-8),(.7,165,6.8,7.8),(.8,165,9,10.5),(.8,140,-10.5,-9.5)]:
   value=derivative(mach=mach,alpha_deg=angle)['combined_pitch_derivative_per_rad']
   self.assertGreaterEqual(value,low);self.assertLessEqual(value,high)
 def test_test_derived_and_author_estimate_regions_are_distinct(self):
  self.assertEqual(derivative(mach=.5,alpha_deg=170)['source_class'],'test_derived_curve')
  self.assertEqual(derivative(mach=.5,alpha_deg=20)['source_class'],'source_curve_with_analytical_estimates')
 def test_no_roll_or_separate_rate_derivative_inferred(self):
  r=derivative(mach=.5,alpha_deg=170)
  self.assertFalse(r['roll_derivative_available']);self.assertFalse(r['separate_rate_derivatives_available'])
  self.assertFalse(r['full_scale_transfer_qualified']);self.assertIsNone(r['measurement_uncertainty'])
  self.assertEqual(r['reference_cg_x_over_d'],-.104)
 def test_extrapolation_and_silent_interpolation_rejected(self):
  for mach,angle in [(0.25,170),(.5,-1),(.5,361),(.5,166),(True,170)]:
   with self.assertRaises(ValueError):derivative(mach=mach,alpha_deg=angle)
  r=derivative(mach=.5,alpha_deg=166,allow_trace_interpolation=True)
  self.assertTrue(r['source_class'].startswith('engineering_interpolation'))
if __name__=='__main__':unittest.main()
