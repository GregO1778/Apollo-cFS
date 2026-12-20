import unittest
from cm_sps_braking import local_vertical,time_entry,attitude_error

class SpsBrakingTests(unittest.TestCase):
    def test_attitude_gate_requires_physical_alignment(self):
        self.assertAlmostEqual(0.,attitude_error(['+00000']*3,[1.,0,0,0],[1.,0,0,0]))
        self.assertGreater(attitude_error(['+01000','+00000','+00000'],[1.,0,0,0],[1.,0,0,0]),9.)
        self.assertAlmostEqual(.01,attitude_error(['+35999','+00000','+00000'],[1.,0,0,0],[1.,0,0,0]))
        with self.assertRaises(ValueError):attitude_error(['     ']*3,[1.,0,0,0],[1.,0,0,0])
    def test_original_lomat_axes(self):
        self.assertEqual([2.,-3.,-1.],local_vertical([1.,0,0],[0,1.,0],[1.,2.,3.]))
        self.assertEqual([2.,-3.,-1.],local_vertical([0,1.,0],[-1.,0,0],[-2.,1.,3.]))
    def test_original_ignition_clock_fields(self):
        self.assertEqual('V25E+00001E+00001E+02345E',time_entry(3683.45))
        self.assertEqual('V25E+00000E+00010E+00000E',time_entry(600))
    def test_invalid_frames_and_clocks_rejected(self):
        with self.assertRaises(ValueError):local_vertical([0,0,0],[1.,0,0],[0,0,0])
        with self.assertRaises(ValueError):local_vertical([1.,0,0],[2.,0,0],[0,0,0])
        for t in (-1,float('nan'),360000,True):
            with self.assertRaises(ValueError):time_entry(t)

if __name__=='__main__':unittest.main()
