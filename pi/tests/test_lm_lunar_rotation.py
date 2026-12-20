import math,unittest
from lm_lunar_rotation import mean_frame,fixed_to_inertial
from rigid_body import cross
class LunarFrameTests(unittest.TestCase):
 def test_frame_preserves_length_and_handedness_over_mission(self):
  for t in (0,400000,1000000):
   m=mean_frame(t,4519577640000//100)['inertial_to_fixed']
   for i in range(3):
    for j in range(3):self.assertAlmostEqual(sum(a*b for a,b in zip(m[i],m[j])),int(i==j),places=12)
   self.assertAlmostEqual(sum(a*b for a,b in zip(cross(m[0],m[1]),m[2])),1,places=12)
   p=fixed_to_inertial([1737400,0,0],t,0,[0,0,0])
   self.assertAlmostEqual(math.hypot(*p),1737400,places=7)
 def test_position_derivative_agrees_with_uniform_rotation_approximation(self):
  p=fixed_to_inertial([1737400,0,0],400000,0,[0,0,0])
  lo=fixed_to_inertial([1737400,0,0],399999,0,[0,0,0]);hi=fixed_to_inertial([1737400,0,0],400001,0,[0,0,0])
  derivative=[(b-a)/2 for a,b in zip(lo,hi)]
  rate=mean_frame(400000,0)['angular_velocity_inertial_rad_s']
  # Mean-frame precession adds <1 mm/s here; uniform MOONRATE intentionally
  # matches P12, rather than pretending to be a modern ephemeris.
  self.assertLess(math.dist(derivative,cross(rate,p)),.001)
 def test_explicit_epoch_required(self):
  for t,e in ((float('nan'),0),(0,True),(0,-1),(0,2**42)):
   with self.assertRaises(ValueError):mean_frame(t,e)
if __name__=='__main__':unittest.main()
