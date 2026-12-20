import unittest
from fractions import Fraction
from agc_state_units import encode, decode
from lm_landing_load import verify, blocks


class LandingLoadTests(unittest.TestCase):
    def test_clock_float_scale_preserves_exact_centiseconds(self):
        for seconds in (0, .01, 1804.8, -1804.8, 406898.09):
            expected = encode(seconds, Fraction(1 << 28, 100))
            self.assertEqual(encode(seconds, (1 << 28) / 100), expected)
            self.assertAlmostEqual(decode(expected, Fraction(1 << 28, 100)), seconds, places=8)

    def test_reference_identity_quantization_and_conflict(self):
        result = verify()
        self.assertEqual(len(result['records']), 84)
        self.assertEqual(result['blocked_records'], [])
        self.assertFalse(result['complete_mission_load'])
        for row in result['records']:
            self.assertEqual(row['compatible'], row['error'] <= row['tolerance'])
        disputed = next(row for row in result['records'] if row['name'] == 'VBRFG*')
        self.assertEqual(disputed['words'], [0o77755, 0o65351])
        self.assertAlmostEqual(disputed['decoded'], -9.16473388671875)

    def test_corroboration_selects_resolved_words_and_preserves_original(self):
        selected=next(r for r in blocks() if r['name']=='VBRFG*')
        self.assertEqual(selected['words'],[0o77755,0o66351])
        for value in (1, 'yes', None):
            with self.assertRaisesRegex(ValueError, 'boolean'):
                blocks(value)
        diagnostic = blocks(published_octal_diagnostic=True)
        self.assertEqual(len(diagnostic), 84)
        self.assertEqual(next(r for r in diagnostic if r['name'] == 'VBRFG*')['words'], [0o77755, 0o65351])


if __name__ == '__main__':
    unittest.main()
