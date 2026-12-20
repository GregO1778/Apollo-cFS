import copy,hashlib,json,math,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import pds_ephemeris as pds

class PdsEphemerisTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.products={c:pds.load(c) for c in pds.SOURCES}
  import csv
  cls.raw=list(csv.DictReader((pds.ROOT/'references/apollo17-pds-v1/as17_pancam_state_vectors.csv').open()))
 def test_upstream_tables_have_all_rows_and_missing_sigmas_remain_missing(self):
  self.assertEqual({c:v['rows'] for c,v in self.products.items()},{'metriccam':1838,'pancam':1413})
  for v in self.products.values():
   self.assertFalse(v['ready']);self.assertIsNone(v['historical_agreement_passed']);self.assertEqual(v['rows_with_complete_sigma'],0)
   self.assertTrue(all(r['source_sigma_si']==[None]*6 for r in v['records']))
 def test_conversion_preserves_source_decimal_and_frame_semantics(self):
  r=self.products['metriccam']['records'][0]
  self.assertEqual(r['position_m'],['1739730.00','131101.000','-683926.000'])
  self.assertEqual(r['velocity_m_s'],['-175.97000','-1541.5000','-546.231000'])
  self.assertEqual(r['selenographic_velocity_kind'],'inertial_components')
  self.assertFalse(r['source_accuracy_qualified'])
 def test_source_inconsistencies_are_exposed_without_mutating_records(self):
  m=self.products['metriccam'];p=self.products['pancam'];self.assertEqual(m['source_rows_with_issues'],1461);self.assertEqual(p['source_rows_with_issues'],57)
  self.assertIn('position_radius_inconsistent_with_printed_precision',m['records'][0]['source_issues'])
  self.assertEqual(m['records'][0]['position_m'][0],'1739730.00')
 def test_printed_precision_intervals_are_not_measurement_accuracy(self):
  self.assertEqual(pds.interval('1.20'),(1.195,1.205));self.assertEqual(pds.interval('1.2E2'),(115.,125.))
  low,high=pds.norm_interval(['0.0','3.0','4.0']);self.assertLess(low,5.);self.assertGreater(high,5.)
  for value in ('','NaN','Infinity','1e500','bad',None):
   with self.subTest(value=value),self.assertRaises(ValueError):pds.number(value)
 def test_timestamp_requires_explicit_valid_mission_date(self):
  for value in ('1973-12-10T21:00:00','1972-12-32T21:00:00','1972-12-10 21:00:00','1972-12-10T25:00:00','1972-12-10T21:00:00+02:00'):
   with self.subTest(value=value),self.assertRaises(ValueError):pds.timestamp(value)
 def test_corrupt_numeric_and_time_values_are_quarantined(self):
  row=copy.deepcopy(self.raw[0]);row['x1950_x']='NaN';row['utc_time_str']='1972-12-32T00:00:00';row['sigma_x']='-1';row['mission']='AS16'
  r=pds.inspect_row(row,start=pds.timestamp('1972-12-10T00:00:00'),stop=pds.timestamp('1972-12-17T00:00:00'))
  self.assertIn('invalid_position_m',r['source_issues']);self.assertIn('invalid_utc',r['source_issues']);self.assertIn('mission_or_camera',r['source_issues']);self.assertIsNone(r['source_sigma_si'][0]);self.assertFalse(r['eligible_for_historical_comparison'])
 def test_unknown_empty_duplicate_and_contaminated_holdouts_rejected(self):
  a=self.products['metriccam']['records'][0]['image']
  for ids,used in [([],[]),(['absent'],[]),([a,a],[]),([a],[a]),([a],['absent'])]:
   with self.subTest(ids=ids,used=used),self.assertRaises(ValueError):pds.holdout_readiness(ids,used)
 def test_same_arc_across_cameras_is_not_independent_holdout(self):
  m=self.products['metriccam']['records'];p=self.products['pancam']['records'];a=next(x for x in m if any(y['orbit']==x['orbit'] for y in p));b=next(y for y in p if y['orbit']==a['orbit'])
  with self.assertRaisesRegex(ValueError,'orbital arc'):pds.holdout_readiness([a['image']],[b['image']])
 def test_different_arc_retains_all_unresolved_qualification_gates(self):
  m=self.products['metriccam']['records'];a=m[0];b=next(x for x in m if x['orbit']!=a['orbit']);r=pds.holdout_readiness([a['image']],[b['image']]);self.assertFalse(r['ready']);self.assertGreaterEqual(len(r['records'][0]['blockers']),3);self.assertIsNone(r['historical_agreement_passed'])
 def test_byte_changed_source_is_rejected(self):
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);c='metriccam'
   for ext in ('csv','xml'):
    raw=(pds.ROOT/f'references/apollo17-pds-v1/as17_{c}_state_vectors.{ext}').read_bytes();(d/f'as17_{c}_state_vectors.{ext}').write_bytes(raw+b' ' if ext=='csv' else raw)
   with self.assertRaisesRegex(ValueError,'identity'):pds.load(c,directory=d)
 def test_unreviewed_schema_and_units_are_rejected_even_with_test_hash(self):
  c='metriccam';base=pds.ROOT/'references/apollo17-pds-v1';original=(base/f'as17_{c}_state_vectors.xml').read_bytes()
  for old,new in [(b'<unit>km</unit>',b'<unit>m</unit>'),(b'<records>1838</records>',b'<records>1</records>'),(b'<name>x1950_x</name>',b'<name>changed</name>')]:
   with self.subTest(old=old),tempfile.TemporaryDirectory() as tmp:
    d=Path(tmp);raw=original.replace(old,new,1);(d/f'as17_{c}_state_vectors.xml').write_bytes(raw);(d/f'as17_{c}_state_vectors.csv').write_bytes((base/f'as17_{c}_state_vectors.csv').read_bytes());sources=copy.deepcopy(pds.SOURCES);sources[c]['xml']=hashlib.sha256(raw).hexdigest()
    with patch.object(pds,'SOURCES',sources),self.assertRaises(ValueError):pds.load(c,directory=d)
if __name__=='__main__':unittest.main()
