import math,unittest
from escape_hold_envelope import angle,windows


class Bounds(unittest.TestCase):
    def check(self,samples):
        return windows(samples,10.,math.radians(5),.05)

    def test_constant_rate_boundary(self):
        for rate,possible in [(.05,True),(.05+math.radians(1),True),(.07,False)]:
            wind=[(i/50,[math.cos(rate*i/50),math.sin(rate*i/50),0.]) for i in range(501)]
            result=self.check(wind)
            self.assertEqual(result,[(0.,10.,possible)])

    def test_endpoints_cannot_hide_internal_reversal(self):
        wind=[(i/50,[1.,0.,0.]) for i in range(501)]
        wind[250]=(5.,[-1.,0.,0.])
        self.assertEqual(self.check(wind),[(0.,10.,False)])
        self.assertAlmostEqual(angle(wind[0][1],wind[250][1]),math.pi)

    def test_gaps_reset_coverage(self):
        wind=[(i/50,[1.,0.,0.]) for i in range(600) if i!=250]
        self.assertFalse(self.check(wind))
        with self.assertRaises(ValueError):self.check(wind+wind)
        with self.assertRaises(ValueError):self.check([(0,[0,0,0])])

