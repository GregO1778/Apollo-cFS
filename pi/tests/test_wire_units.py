import unittest

from agc_downlink_history import Definitions
from agc_timer_history import clock_pair
from agc_wire_vectors import state_vector


class WireUnits(unittest.TestCase):
    def test_clock_carry(self):
        self.assertEqual(clock_pair(0, 0o37777) + 1, clock_pair(1, 0))
        self.assertEqual(clock_pair(2, 3), 32771)

    def test_invalid_halves(self):
        for x in (-1, 0o40000, 0o77777, False, 1.5):
            with self.assertRaises(ValueError):
                clock_pair(0, x)
            with self.assertRaises(ValueError):
                clock_pair(x, 0)

    def packet(self, program):
        words = [0o77777, 0o77340] + [0] * 198
        words[2] = 1
        words[8] = 128
        words[102:104] = [0o77776, 0o77777]
        words[113] = 1
        return Definitions(program).decode(words)

    def test_cross_vehicle_identity_and_units(self):
        for program, cm, lm in [('Artemis072', 'own_', 'other_'),
                                ('Luminary210', 'other_', 'own_')]:
            actual = state_vector(self.packet(program))
            self.assertEqual(actual[cm+'position_m'], [32768, 0, 0])
            self.assertEqual(actual[lm+'position_m'], [-32768, 0, 0])
            self.assertEqual(actual[cm+'velocity_m_s'], [100, 0, 0])
            self.assertEqual(actual[lm+'velocity_m_s'], [0, 0, 100 / 2**21])

    def test_mismatched_raw_or_definition(self):
        packet = self.packet('Luminary210')
        packet['raw_words'][2] = 2
        with self.assertRaises(ValueError):
            state_vector(packet)
        packet = self.packet('Artemis072')
        next(x for x in packet['fields'] if x['index'] == 8)['scale_text'] = 'B8'
        with self.assertRaises(ValueError):
            state_vector(packet)
