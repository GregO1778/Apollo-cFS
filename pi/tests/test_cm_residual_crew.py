import unittest
from cm_residual_crew import translation_word,pulse_seconds
class ResidualCrewTests(unittest.TestCase):
 def test_neutral_and_deadband(self):
  self.assertEqual(translation_word([.06,-.06,0]),0o37777)
 def test_axes_and_polarity(self):
  for axis,contacts in enumerate(((0o100,0o200),(0o400,0o1000),(0o2000,0o4000))):
   for sign,contact in zip((1,-1),contacts):
    v=[0,0,0];v[axis]=sign
    self.assertEqual(translation_word(v),0o37777 & ~contact)
 def test_simultaneous_preserves_rotation_and_mode(self):
  self.assertEqual(translation_word([1,-1,1]),0o37777 & ~(0o100|0o1000|0o2000))
 def test_bad_display_fails(self):
  for v in ([1,2],[0,0,float('nan')],[0,0,float('inf')]):
   with self.assertRaises(ValueError):translation_word(v)
  with self.assertRaises(ValueError):translation_word([0,0,0],0)

 def test_pulse_limits_and_input_grid(self):
  self.assertEqual(pulse_seconds([0,0,0]),0.)
  self.assertEqual(pulse_seconds([2,-1,.5]),1.)
  pulse=pulse_seconds([.061,1,0])
  self.assertGreaterEqual(pulse,.1);self.assertLessEqual(pulse*.2,.061)
  self.assertAlmostEqual(pulse/.02,round(pulse/.02))
  with self.assertRaises(ValueError):pulse_seconds([0,0,float('nan')])

 def test_midcourse_pulses_remain_bounded(self):
  self.assertEqual(pulse_seconds([4,-3,2],.15,10.),10.)
  self.assertEqual(pulse_seconds([.1,-.1,0],.15,10.),0.)
  for limit in (0,11,float('nan')):
   with self.assertRaises(ValueError):pulse_seconds([4,0,0],.15,limit)

 def test_midcourse_returns_to_short_pulses_near_endpoint(self):
  self.assertEqual(pulse_seconds([.7,-.6,.5],.25,10.),1.)
  self.assertEqual(pulse_seconds(iter([.7,-.6,.5]),.25,10.),1.)
