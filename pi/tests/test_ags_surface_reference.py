import unittest,math
from pathlib import Path
from ags_surface_reference import matrix,reference,angular_velocity,rotate
ROOT=Path(__file__).resolve().parents[1]
class SurfaceReferenceTests(unittest.TestCase):
 def test_moon_matrices_preserve_lengths_and_handedness(self):
  for seconds in (0,153.5,463.9,1094.3):
   m=matrix(seconds)
   for i in range(3):
    for j in range(3):self.assertAlmostEqual(sum(m[i][k]*m[j][k] for k in range(3)),int(i==j),places=8)
   cross=[m[0][1]*m[1][2]-m[0][2]*m[1][1],m[0][2]*m[1][0]-m[0][0]*m[1][2],m[0][0]*m[1][1]-m[0][1]*m[1][0]]
   self.assertLess(math.dist(cross,m[2]),1e-8)
 def test_reference_maps_rotation_to_pinned_fp8_compensation(self):
  w=rotate(reference(),angular_velocity(0));expected=[-v/(2**31*.02) for v in (7,-114,7)]
  self.assertLess(math.dist(w,expected),3e-9)
  for a,b in zip(w,expected):self.assertGreater(a*b,0)
 def test_transcribed_constants_match_pinned_original_sources(self):
  constants=(ROOT/'original/programs/Luminary210/CONTROLLED_CONSTANTS.agc').read_text()
  for name,value in [('COSI','9.996417320'),('SINI','2.676579050'),('NODDOT','-1.703706128'),('FDOT','4.253263471'),('BDOT','-1.145529390'),('NODIO','8.788308600'),('FSUBO','6.552737750')]:
   self.assertTrue(any(line.startswith(name+' ') and value in line for line in constants.splitlines()),name)
if __name__=='__main__':unittest.main()
