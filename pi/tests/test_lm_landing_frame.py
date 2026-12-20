import math,unittest
from lm_landing_frame import landing_frame
from reference_frames import rotate
from lm_star_alignment import procedure,assess
from navigation_initialization import run_native
class LandingFrameTests(unittest.TestCase):
 def test_axes_are_right_handed_and_match_quaternion(self):
  for position,tangent in (([1,0,0],[0,0,1]),([-1,0,0],[0,0,-1]),([0,-1,0],[0,0,1]),([-376774,1566117,651059],[-1566117,-376774,0])):
   result=landing_frame(position,tangent);q=result['stable_to_inertial']
   axes=result['axes_inertial']
   for name,unit in zip(('vertical','out_of_plane','downrange'),([1,0,0],[0,1,0],[0,0,1])):
    for a,b in zip(rotate(q,unit),axes[name]):self.assertAlmostEqual(a,b)
   self.assertAlmostEqual(sum(a*b for a,b in zip(axes['vertical'],axes['downrange'])),0)
 def test_invalid_geometry(self):
  for position,tangent in (([0,0,0],[0,0,1]),([1,0,0],[2,0,0]),([1,0,0],[0,float('nan'),1])):
   with self.assertRaises(ValueError):landing_frame(position,tangent)
 def test_original_p51_computes_supplied_landing_frame(self):
  q=landing_frame([-376774,1566117,651059],[-1566117,-376774,0])['stable_to_inertial']
  report=run_native({'procedure':procedure(q)})
  self.assertTrue(report['passed'],report.get('error'))
  result=assess(report,body_to_inertial=q)
  self.assertTrue(result['passed'],result)
  self.assertLess(result['max_reference_error'],.001)
  self.assertFalse(result['physical_alignment_validated'])
if __name__=='__main__':unittest.main()
