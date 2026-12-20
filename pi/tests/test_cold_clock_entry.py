import unittest
from ags_recovery_clock import entry
class ColdClockEntryTests(unittest.TestCase):
 def test_minute_and_hour_boundaries(self):
  for ticks,parts in ((3000,['+00000','+00001','+00000']),(180000,['+00001','+00000','+00000']),(183001,['+00001','+00001','+00002']),(-183001,['-00001','-00001','-00002'])):
   with self.subTest(ticks=ticks):self.assertEqual(entry(ticks,allow_hours=True)['registers'],parts)
 def test_warm_envelope_preserved(self):
  for ticks in (-3000,3000):
   with self.assertRaises(ValueError):entry(ticks)
 def test_negative_zero_input_is_positive_but_display_is_signed(self):
  self.assertEqual(entry(-3000,allow_hours=True)['keys'],'V25E+00000E-00001E+00000E')
  self.assertEqual(entry(-3000,allow_hours=True)['registers'],['-00000','-00001','-00000'])
 def test_invalid_or_overflow_rejected(self):
  for ticks in (True,1.5,1<<27,-(1<<27)):
   with self.assertRaises(ValueError):entry(ticks,allow_hours=True)
  with self.assertRaises(ValueError):entry(1,allow_hours=1)
