import math,unittest
from decimal import Decimal
from ape_reference import load,holdout_readiness,rotate_inertial_components
class ApeReferenceTests(unittest.TestCase):
 def test_fourteen_source_vectors_have_exact_si_conversions(self):
  d=load();self.assertEqual(len(d['states']),14)
  first=d['states'][0];self.assertEqual(first['position_m'],['1618822.8000','964246.3000','675155.9000']);self.assertEqual(first['velocity_m_s'],['869.8000','-1269.2000','-66.5000'])
  self.assertEqual(first['pdf_page'],10)
  for row in d['states']:
   self.assertEqual(row['printed_rounding_allowance_m'],'0.05');self.assertIsNone(row['measurement_uncertainty']);self.assertFalse(row['used_by_simulation'])
   radius=sum(Decimal(x)**2 for x in row['position_m']).sqrt()
   self.assertGreater(radius,Decimal('1738090'));self.assertLess(radius,Decimal('2100000'))
 def test_printed_anomalies_are_retained_not_silently_corrected(self):
  rows={x['revolution']:x for x in load()['states']}
  self.assertEqual(rows[29]['printed_time_from_base'],'14:54:48.39248');self.assertEqual(rows[29]['position_km'][0],'1429.2959');self.assertEqual(len(rows[29]['anomalies']),2)
  self.assertEqual(rows[66]['printed_time_from_base'],'115:05:35.15633');self.assertTrue(rows[66]['anomalies'])
 def test_vectors_do_not_resolve_missing_accuracy_or_epoch(self):
  r=holdout_readiness(['ape-mapping-rev-2'],[]);self.assertFalse(r['ready']);self.assertTrue(r['records'][0]['full_vector_available']);self.assertEqual(len(r['records'][0]['blockers']),3);self.assertIsNone(r['historical_agreement_passed'])
 def test_unknown_contaminated_empty_and_duplicate_holdouts_rejected(self):
  for ids,used in [([],[]),(['absent'],[]),(['ape-mapping-rev-2'],['ape-mapping-rev-2']),(['ape-mapping-rev-2']*2,[])]:
   with self.assertRaises(ValueError):holdout_readiness(ids,used)
 def test_inertial_velocity_is_rotated_without_fictitious_spin_term(self):
  r=rotate_inertial_components([1000,2000,3000],[1,2,3],[[0,-1,0],[1,0,0],[0,0,1]])
  self.assertEqual(r['position_m'],[-2000,1000,3000]);self.assertEqual(r['velocity_m_s'],[-2,1,3]);self.assertFalse(r['frame_model_qualified'])
  for matrix in ([[1,0,0],[0,1,0],[0,0,-1]],[[2,0,0],[0,1,0],[0,0,1]]):
   with self.assertRaises(ValueError):rotate_inertial_components([1,2,3],[4,5,6],matrix)
if __name__=='__main__':unittest.main()
