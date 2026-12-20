import math,unittest
from cm_braking_attitude import axial_target
from reference_frames import rotate

class AxialAttitudeTests(unittest.TestCase):
    def test_body_x_aligns_with_relative_velocity(self):
        for q in ([1.,0,0,0],[math.cos(.4),0,math.sin(.4),0]):
            desired=[2.,-1.,3.];result=axial_target(desired,[0.,0.,0.],q)
            self.assertAlmostEqual(math.hypot(*result),1.,places=12)
            for a,b in zip(rotate(result,[1.,0,0]),desired):self.assertAlmostEqual(a,b/math.hypot(*desired),places=12)
    def test_already_aligned_retains_attitude(self):
        q=[math.cos(.3),math.sin(.3),0.,0.]
        self.assertEqual(q,axial_target([2.,0,0],[0.,0,0],q))
    def test_ambiguous_and_small_or_invalid_vectors_rejected(self):
        for v in ([-1.,0,0],[.1,0,0],[float('inf'),0,0]):
            with self.assertRaises(ValueError):axial_target(v,[0.,0,0],[1.,0,0,0])

if __name__=='__main__':unittest.main()
