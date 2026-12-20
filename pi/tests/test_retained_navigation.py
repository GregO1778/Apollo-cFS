import unittest
from ags_retained_recovery import execute
class RetainedNavigationTests(unittest.TestCase):
 def test_original_restart_then_fresh_transfer_and_software_alignment(self):
  f=execute();self.assertTrue(f['passed'],f['transfer']);self.assertTrue(f['software_alignment']);self.assertTrue(f['navigation_reference']['passed']);self.assertEqual(f['modes'][0]['duration_seconds'],2.0)
  self.assertGreater(f['transfer']['complete_at'],f['reset_sequence']/50)
  self.assertEqual(f['transfer']['received'],f['transfer']['expected']);self.assertTrue(f['transfer']['data_consumed'])
  self.assertFalse(f['physical_alignment_recovered']);self.assertFalse(f['flight_controls_reconnected'])
if __name__=='__main__':unittest.main()
