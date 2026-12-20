import copy,unittest
from test_escape_recovery import configuration
from saturn_flight import SaturnFlight
class EscapeTerminalTests(unittest.TestCase):
 def model(self,powered=True):
  c=configuration();c['position_m']=[1000050.,0.,0.];c['velocity_m_s']=[0.,0.,0.];c['mu_m3_s2']=1e12;c['escape']['motor_failed']=True;c['escape']['tower_jettison']['simulated_crew_delay_s']=12.
  for ch in c['escape']['tower_jettison']['circuits'].values():ch['powered']=powered
  p=SaturnFlight(c);p.ground_ignite();return p
 def contact(self,p):
  for _ in range(600):
   p.advance(p.seconds+.02)
   if p.bodies and p.bodies[0].impact is not None:return p.bodies[0].snapshot()
  self.fail('Expected physical impact before delayed timer')
 def test_delayed_timer_cannot_split_or_reanimate_impacted_assembly(self):
  p=self.model();at_contact=self.contact(p)
  for _ in range(700):p.advance(p.seconds+.02)
  self.assertIsNone(p.fault);self.assertEqual(p.bodies[0].snapshot(),at_contact);self.assertEqual(len(p.bodies),1)
  self.assertTrue(p.escape.jettison.requested);self.assertFalse(p.escape.jettison.released);self.assertEqual(p.escape.jettison.motor.burned,0.)
  self.assertIsNone(p.escape.recovery.started);self.assertGreater(p.seconds,at_contact['seconds'])
 def test_restored_power_after_impact_preserves_terminal_state(self):
  p=self.model(False);at_contact=self.contact(p)
  while p.seconds<13:p.advance(p.seconds+.02)
  p.set_abort_tower_power(2,True)
  for _ in range(20):p.advance(p.seconds+.02)
  self.assertEqual(p.bodies[0].snapshot(),at_contact);self.assertFalse(p.escape.jettison.released);self.assertIsNone(p.fault)
if __name__=='__main__':unittest.main()
