import unittest
from escape_canard import EscapeCanard
from test_escape_canard import configuration,body,air
from saturn_atmosphere import SaturnAtmosphere
class CanardClockBoundaryTests(unittest.TestCase):
 def test_command_never_precedes_actual_due_epoch(self):
  for gap in (5e-13,1e-13,1e-10):
   with self.subTest(gap=gap):
    c=configuration();m=EscapeCanard(c);b=body();due=c['delay_s'];b.seconds=due-.02-gap
    m.wrench(b,.02,0.,SaturnAtmosphere(air()))
    self.assertFalse(m.commanded)
    b.seconds+=.02
    m.wrench(b,.001,0.,SaturnAtmosphere(air()))
    self.assertTrue(m.commanded)
    self.assertTrue(all(x['commanded_at']==due for x in m.power.channels.values()))
if __name__=='__main__':unittest.main()
