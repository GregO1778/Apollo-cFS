import unittest

from as512_interrupted_transmissions import dual_counter, transmission_sites, listing


class ReceiverTests(unittest.TestCase):
    def test_packed_independent_channels(self):
        f = dict(sequence=8, cycle=134, address=0o14, value=(4095<<14)|1)
        x = dual_counter(f, 0)
        self.assertEqual(x['axis'], 'Y')
        self.assertEqual(x['counts'], [4095,1])
        self.assertAlmostEqual(x['phase_m_s'][0], 204.75)
        self.assertFalse(x['agree'])

    def test_overlapping_port_in_other_mode(self):
        f = dict(sequence=5, cycle=4, address=0o10, value=0x3000)
        self.assertIsNone(dual_counter(f, 1))
        with self.assertRaises(ValueError):
            dual_counter(f, 0)

    def test_expanded_sites(self):
        sites = transmission_sites(listing())
        self.assertEqual(len(sites), 247)
        self.assertEqual(sites['4 03 1 335'][1:], ('V.DVC2', 1, 0o10))
        self.assertEqual(sites['4 00 1 266'][1:], ('D.VACX', 0, 0o10))

    def test_counter_emission_timing(self):
        from as512_interrupted_transmissions import counter_timing
        rows = [dict(sequence=i, lvdc_ticks=i*168, axis=a) for i,a in enumerate("XYZX")]
        self.assertEqual(counter_timing(rows)['axes']['X']['max_interval_ticks'], 504)
        for bad in (rows[:2], rows[::-1], rows+rows[-1:]):
            with self.assertRaises(ValueError):
                counter_timing(bad)
