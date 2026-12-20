import math,unittest
from unittest.mock import patch
from apollo17_calibration import gyro_profile
from ags_gyro_calibration import calibration_input,execute
class ReportedGyroTests(unittest.TestCase):
 def test_measured_phases_signed_units_include_zero(self):
  for phase,values in [('flight_load',[0,1.01,.23]),('system_activation',[-.32,.87,.63]),('post_landing',[-.33,.85,.07]),('pre_lift_off',[-.29,.8,-.98])]:
   with self.subTest(phase=phase):
    config,source=gyro_profile(phase)
    for actual,expected in zip(config['bias_rad_s'],values):self.assertAlmostEqual(actual,math.radians(expected)/3600,places=18)
    self.assertEqual(source['ags_phase'],phase);self.assertFalse(source['full_mission_validated'])
    bias,provenance=calibration_input('apollo17-'+phase.replace('_','-'));self.assertEqual(bias,config['bias_rad_s']);self.assertEqual(provenance,source)
 def test_gyro_only_measurements_do_not_invent_accelerometer_measurements(self):
  config,source=gyro_profile('post_landing');self.assertEqual(set(config),{'bias_rad_s'})
  self.assertNotIn('bias_m_s2',config)
 def test_absent_measured_phases_are_not_interpolated(self):
  for phase in ('post_ascent','post_docking','preflight_mean','preflight_standard_deviation','unknown'):
   with self.subTest(phase=phase),self.assertRaises(ValueError):gyro_profile(phase)
 def test_invalid_or_missing_source_cannot_start_computers(self):
  with patch('ags_gyro_calibration.recovery') as run:
   for case in ('unknown','apollo17-post-ascent',None,3):
    with self.assertRaises(ValueError):execute(case=case)
   with patch('apollo17_calibration.hashlib.sha256') as digest:
    digest.return_value.hexdigest.return_value='0'*64
    with self.assertRaisesRegex(ValueError,'source hash'):execute(case='apollo17-flight-load')
   run.assert_not_called()
if __name__=='__main__':unittest.main()
