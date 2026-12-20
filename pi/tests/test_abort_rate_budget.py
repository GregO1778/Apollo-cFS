import math,unittest
from abort_rate_audit import audit
from lm_contact_budget import compression_bound,audit as contact

def trajectory(speed):
 rows=[dict(seconds=i/100,canard_deployed=True,angle_deg=1,
            body_to_inertial=[(-1)**i*math.cos(speed*i/200),0,(-1)**i*math.sin(speed*i/200),0],
            body_rate_rad_s=[0,0,0]) for i in range(1201)]
 q=dict(configuration=dict(maximum_angle_deg=5,maximum_rate_rad_s=.05,hold_s=10),observations=rows)
 return dict(escape=dict(tower_jettison=dict(simulated_crew_qualification=q))),rows

class Budget(unittest.TestCase):
 def test_double_cover(self):
  self.assertFalse(audit(trajectory(.05)[0])['all_hold_windows_excluded'])
  self.assertTrue(audit(trajectory(.06)[0])['all_hold_windows_excluded'])
 def test_missing(self):
  p,rows=trajectory(.2)
  del rows[30:36]
  with self.assertRaises(ValueError):audit(p)
 def test_late_violation(self):
  p,rows=trajectory(0)
  rows[-1]['body_to_inertial']=[0,0,1,0]
  self.assertFalse(audit(p)['all_hold_windows_excluded'])
 def test_compression(self):
  self.assertLess(compression_bound(15025.3,2,45000),.8)
  self.assertGreater(compression_bound(15025.3,3,45000),.8)
  with self.assertRaises(ValueError):compression_bound(-1,1,50000)
 def test_balance(self):
  self.assertEqual(contact()['cases'],1728)
