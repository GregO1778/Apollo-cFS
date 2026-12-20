import copy
import math
import unittest
from lvda_accelerometers import Accelerometers, pack, unpack, changes


class Counters(unittest.TestCase):
    def test_all_values_both_channels_and_wraps(self):
        for n in range(4096):
            self.assertEqual(unpack(pack(n, 4095-n)), (n, 4095-n))
            self.assertEqual(changes(pack(n, n), pack((n+1)%4096, (n-1)%4096)), (1,-1))
        for invalid in (-1, 1<<26, 0x1000, 0x2000, True):
            with self.assertRaises(ValueError):unpack(invalid)
        with self.assertRaises(ValueError):changes(pack(0,0),pack(2048,0))

    def test_force_integration_quantization_and_channel_independence(self):
        c=Accelerometers([pack(4090,2)]*3, [[.025,.025]]*3)
        for k in range(1000):
            c.integrate([[.0023,-.0017],[0.,0.],[-.0031,.0041]])
            frames=c.sample(k)
        self.assertEqual([f['port'] for f in frames], [0o127,0o117,0o107])
        for axis, dv in enumerate(([2.3,-1.7],[0.,0.],[-3.1,4.1])):
            for ch in range(2):
                self.assertAlmostEqual(c.totals[axis][ch]*.05+c.phase[axis][ch]-.025,dv[ch],12)
                self.assertLessEqual(abs(c.totals[axis][ch]*.05-dv[ch]),.05)
        self.assertNotEqual(c.totals[0][0],c.totals[0][1])

    def test_atomic_fault_and_alias_rejection(self):
        for bad in ([[.1,.1],[0.,math.nan],[0.,0.]],[[102.4,0.],[0.,0.],[0.,0.]]):
            c=Accelerometers([0]*3,[[0.,0.]]*3);before=c.snapshot()
            with self.assertRaises(ValueError):c.integrate(bad)
            after=c.snapshot();self.assertTrue(after.pop('fault'));before.pop('fault')
            self.assertEqual(before,after)
            with self.assertRaises(ValueError):c.sample(1)

    def test_publication_monotonic_and_does_not_rezero_counters(self):
        c=Accelerometers([pack(10,20)]*3, [[0.,0.]]*3)
        c.integrate([[1.,1.]]*3)
        a=c.sample(10);b=c.sample(11)
        self.assertEqual([f['value'] for f in a],[pack(30,40)]*3)
        self.assertEqual([f['value'] for f in a],[f['value'] for f in b])
        with self.assertRaises(ValueError):c.sample(11)


if __name__=='__main__':unittest.main()
