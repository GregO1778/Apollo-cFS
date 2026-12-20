import math
import unittest
from cm_entry_envelope import assess_hold


class EnvelopeTests(unittest.TestCase):
    def test_explicit_source_envelope_and_independent_failures(self):
        r = assess_hold([5., 5., 8., 4.])
        self.assertTrue(r['attitude_passed'] and r['rate_passed'])
        self.assertFalse(r['historical_flight_validated'])
        for axis in range(4):
            values = [5., 5., 8., 4.]; values[axis] += .001
            r = assess_hold(values)
            self.assertFalse(r['attitude_passed'] if axis < 3 else r['rate_passed'])

    def test_invalid_observations_cannot_pass(self):
        for values in ([0., 0., math.nan, 0.], [0., 0., math.inf, 0.], [-1., 0., 0., 0.], [0.]):
            with self.assertRaises(ValueError): assess_hold(values)
