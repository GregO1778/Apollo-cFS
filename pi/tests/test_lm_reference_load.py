import unittest
from lm_reference_load import verify, initialize
from agc_state_units import decode


class ReferenceLoad(unittest.TestCase):
    def test_final_overrides_and_navigation_epoch_are_distinct(self):
        r=verify();site=r['source']['site_and_landing_time']
        before=[int(w,8) for w in site['initial_words_octal']]
        self.assertNotEqual(before[:6],r['site_time_words'][:6])
        self.assertAlmostEqual(r['landing_time_seconds']-decode(before[6:],2**28)/100,14.31,places=8)
        self.assertEqual(r['navigation_epoch_seconds'],405600.)
        self.assertGreater(r['navigation_epoch_seconds'],405576.63)
        self.assertLess(r['orthogonality_residual'],3e-8)

    def test_existing_valid_alignment_is_not_overwritten(self):
        class Aligned:
            program='Luminary210'
            def command(self,command):
                if command['command']!='state':raise AssertionError('Input sent before safety check')
                return dict(pgns_initialization=dict(reference_matrix_valid=1))
        with self.assertRaisesRegex(ValueError,'unaligned'):initialize(Aligned())


if __name__=='__main__':unittest.main()
