import unittest
from validate_ptc import check_listing


class PtcValidationTests(unittest.TestCase):
    def test_exact_zero_summary(self):
        self.assertEqual(check_listing('Implementation errors: 0\n Errors: 0\n Mismatches: 0 (vs archive.tsv)\n')['Mismatches'], 0)

    def test_missing_nonzero_and_duplicate_results_rejected(self):
        valid = 'Implementation errors: 0\nErrors: 0\nMismatches: 0\n'
        for text in (valid.replace('Mismatches: 0', 'Mismatches: 1'),
                     valid.replace('Errors: 0', 'Errors: 2'),
                     valid.replace('Implementation errors: 0\n', ''),
                     valid + 'Mismatches: 0\n'):
            with self.subTest(text=text), self.assertRaises(ValueError): check_listing(text)


if __name__ == '__main__': unittest.main()
