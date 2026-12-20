import unittest
from apollo17_navigation_load import verify,native_acceptance
from navigation_initialization import matrix_words


class Apollo17NavigationLoadTests(unittest.TestCase):
    def test_archived_values_and_lossless_matrix_encoding(self):
        r=verify();lm=r['loads']['LM'];cm=r['loads']['CM']
        self.assertEqual(lm['tephem_centiseconds'],4537038000)
        self.assertEqual(cm['tephem_centiseconds'],4527360000)
        self.assertEqual(matrix_words(lm['matrix_rows'])['words'],lm['matrix_words'])
        self.assertNotIn('matrix_words',cm)
        self.assertFalse(r['full_navigation_initialization_validated'])

    def test_original_program_storage_loads_leave_alignment_clear(self):
        r=native_acceptance()
        self.assertEqual(set(r['transport']),{'LM','CM'})
        for result in r['transport'].values():
            self.assertTrue(result['passed'])
            self.assertEqual(result['reference_matrix_valid'],0)


if __name__=='__main__':unittest.main()
