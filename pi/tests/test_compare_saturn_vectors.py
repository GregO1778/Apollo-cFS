import copy,json,unittest
from pathlib import Path
from compare_saturn_vectors import evaluate,references

class VectorComparisonTests(unittest.TestCase):
 def setUp(self):self.record=json.loads((Path(__file__).parent/'fixtures/saturn-parking-record.json').read_text())
 def compare(self):return evaluate(self.record,frame='PACSS13',simulation_zero_range_seconds=-16.96,reference_used_as_forcing=False)
 def test_known_vector_offset_and_missing_coverage(self):
  ref=next(r for r in references()['records'] if r['range_seconds']==712.65)
  for row in self.record['trajectory_samples']:
   row['position_m']=[v+d for v,d in zip(ref['position_m'],[3,4,0])]
   row['velocity_m_s']=[v+d for v,d in zip(ref['velocity_m_s'],[0,0,2])]
  result=self.compare();self.assertEqual(len(result['comparisons']),1)
  c=result['comparisons'][0];self.assertAlmostEqual(c['position_error_m'],5);self.assertAlmostEqual(c['velocity_error_m_s'],2)
  self.assertFalse(result['selected_holdout_coverage_complete']);self.assertIsNone(result['historical_agreement_passed'])
 def test_bad_image_health_is_not_a_comparison_pass(self):
  self.record['passed']=False
  with self.assertRaises(ValueError):self.compare()
 def test_reference_has_six_components_and_source_identity(self):
  data=references();self.assertEqual(len(data['records']),27)
  self.assertEqual(data['records'][0]['position_m'],[6373613,17618,13520])
  self.assertEqual(data['records'][-1]['velocity_m_s'],[-7656,-45.2,-2145.7])

if __name__=='__main__':unittest.main()
