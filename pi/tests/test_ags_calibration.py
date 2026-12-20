import copy,gzip,json,unittest
from pathlib import Path
from ags_calibration_evidence import assess
from ags_accelerometer_calibration import execute

class CalibrationTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.flights=[json.loads(gzip.decompress((Path(__file__).parent/'fixtures'/('ags_calibration_'+c+'.json.gz')).read_bytes())) for c in ('positive','negative')]
 @classmethod
 def tearDownClass(cls):
  del cls.flights
 def test_both_polarities(self):
  for f in self.flights:
   result=assess(f);self.assertTrue(result['passed'],result)
 def test_reported_profiles_preserve_signed_units_and_missing_zero(self):
  from ags_accelerometer_calibration import calibration_input
  for case,expected in [('apollo17-flight-load',[.0006080123,-.00212804305,.0006080123]),('apollo17-system-activation',[.00091201845,-.00212804305,0.]),('apollo17-post-ascent',[.00034323275,-.00236340265,.0003726527]),('apollo17-post-docking',[.00036284605,-.0023732093,.00036284605])]:
   with self.subTest(case=case):
    bias,source=calibration_input(case)
    for actual,wanted in zip(bias,expected):self.assertAlmostEqual(actual,wanted,places=14)
    self.assertFalse(source['full_mission_validated']);self.assertFalse(source['gyro_drift_injected'])
 def test_reported_source_identity_is_checked_before_original_execution(self):
  from unittest.mock import patch
  with patch('apollo17_calibration.hashlib.sha256') as digest,patch('ags_accelerometer_calibration.recovery') as run:
   digest.return_value.hexdigest.return_value='0'*64
   with self.assertRaisesRegex(ValueError,'source hash'):execute(case='apollo17-flight-load')
   run.assert_not_called()
 def test_invalid_case_before_start(self):
  with self.assertRaises(ValueError):execute(case='unknown')
 def test_rejects_corrupted_evidence(self):
  changes=[lambda c:c.__setitem__('samples',[]),lambda c:c['samples'][0]['original']['matrix_words'].__setitem__(0,0),lambda c:c['rows'][0]['original_cycles'].__setitem__('AGS',0),lambda c:c['samples'][0].__setitem__('sequence',0),lambda c:c['rows'][100]['after']['asa_total'].__setitem__(0,c['rows'][100]['after']['asa_total'][0]+3),lambda c:c['rows'][100].__setitem__('input32',32767),lambda c:c['rows'][100]['after'].__setitem__('engine',True),lambda c:c['rows'][100].__setitem__('mode',65536),lambda c:c['rows'][100].__setitem__('sequence',0),lambda c:c['samples'][10]['original']['gyro_words'].__setitem__(0,1),lambda c:c.__setitem__('requires_navigation_refresh',False),lambda c:c['rows'][-1].__setitem__('bias_words',[0,0,0])]
  for i,change in enumerate(changes):
   with self.subTest(i=i):
    f=copy.deepcopy(self.flights[0]);change(f['flight_continuation']['calibration']);self.assertFalse(assess(f)['passed'])
