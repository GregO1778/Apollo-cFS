import unittest
from mission_reference_qualification import entry_source_review, state_holdout_readiness

class ReferenceQualificationTests(unittest.TestCase):
    def test_prediction_provenance_is_preserved(self):
        r = entry_source_review()
        self.assertEqual(r['source']['pdf_page'], 220)
        self.assertEqual(r['classification'], 'preflight_prediction')
        self.assertFalse(r['measured_history_eligible'])
        self.assertEqual(r['apollo17']['inertial_entry_speed_ft_s'], 36090)
    def test_entry_prediction_does_not_become_measured_holdout(self):
        r = state_holdout_readiness(['entry_interface'], [])
        self.assertFalse(r['ready'])
        self.assertIsNone(r['historical_agreement_passed'])
        self.assertTrue(any('predictions' in x for x in r['records'][0]['blockers']))
    def test_sparse_lunar_scalars_do_not_become_full_trajectory(self):
        r = state_holdout_readiness(['ascent_insertion', 'lunar_docking'], ['pdi'])
        self.assertFalse(r['ready'])
        self.assertTrue(all(len(row['blockers']) == 2 for row in r['records']))
    def test_unknown_contaminated_and_empty_holdouts_rejected(self):
        for selected, inputs in [(['made_up'], []), (['pdi'], ['pdi']), ([], [])]:
            with self.subTest(selected=selected), self.assertRaises(ValueError):
                state_holdout_readiness(selected, inputs)

if __name__ == '__main__':
    unittest.main()
