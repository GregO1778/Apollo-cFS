import unittest
from lvda_resolvers import pack, unpack, ideal_count, ideal_inputs


class Resolvers(unittest.TestCase):
    def test_counter_layout_and_disagreement(self):
        for count in range(2048):
            for flag in (False, True):
                self.assertEqual(unpack(pack(count, 2047-count, flag)),
                                 (count, 2047-count, flag))
        self.assertEqual(pack(2047, 2047, True), 0x3ffc7ff)
        for bad in (-1, 1 << 26, 0x800, 0x1000, 0x2000, True):
            with self.assertRaises(ValueError): unpack(bad)

    def test_periodic_conversion_and_negative_angles(self):
        for backup, period in ((False, 5.625), (True, 180.)):
            for turns in range(-4, 5):
                self.assertEqual(ideal_count(turns*period, backup=backup), 0)
                self.assertEqual(ideal_count((turns+.5)*period, backup=backup), 1008)
            self.assertEqual(ideal_count(-period/2016, backup=backup), 2015)
        self.assertEqual(ideal_count(90., backup=True), 1008)
        for bad in (True, float('nan'), float('inf'), '0'):
            with self.assertRaises(ValueError): ideal_count(bad)

    def test_original_minor_loop_axis_ports(self):
        inputs = ideal_inputs([5.625/2, 5.625/4, 5.625/8])
        self.assertEqual([p['port'] for p in inputs],
                         [0o223, 0o363, 0o353])
        self.assertEqual([unpack(p['value'])[0] for p in inputs[:3]], [1008, 504, 252])
        for item in inputs:
            a, b, disagreement = unpack(item['value'])
            self.assertEqual(a, b)
            self.assertFalse(disagreement)


if __name__ == '__main__': unittest.main()
