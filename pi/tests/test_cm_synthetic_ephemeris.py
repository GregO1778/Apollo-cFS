import unittest
from cm_synthetic_ephemeris import words,gravity
from agc_state_units import decode


class EphemerisTests(unittest.TestCase):
    def test_constant_polynomial_and_solar_plane(self):
        w=words();self.assertEqual(len(w),77)
        self.assertEqual(w[:57],[0]*57)
        self.assertAlmostEqual(decode(w[57:59],2**31),384400000.,delta=8.)
        self.assertAlmostEqual(decode(w[63:65],2**38),149600000000.,delta=1024.)
        self.assertAlmostEqual(decode(w[71:73],51200.),30000.,delta=.001)
        self.assertEqual(w[-2:],[0,0])
        self.assertGreater(gravity()['j2'],.00108);self.assertLess(gravity()['j2'],.00109)
