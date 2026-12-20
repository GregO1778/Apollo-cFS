import copy,unittest
from abort_sequence import configuration as timers
from test_escape_recovery import configuration as base
from test_escape_canard import configuration as canard
from saturn_flight import SaturnFlight

def configuration():
 c=base();e=c['escape'];e['tower_jettison']['simulated_crew_delay_s']=None;e['canard']=canard();e['canard']['delay_s']=.2;e['automatic_sequence']=timers();e['automatic_sequence'].update(canard_delay_s=.2,tower_delay_s=.8);return c

def advance(p,end):
 while p.seconds<end-1e-9:p.advance(min(end,p.seconds+.02))

class AutomaticEscapeTests(unittest.TestCase):
 def test_actual_abort_contact_not_release_owns_timers(self):
  p=SaturnFlight(configuration());advance(p,3.);e=p.escape;r=next(x['seconds'] for x in e.events if x['event']=='eds_escape_request');self.assertLess(r,e.release_seconds)
  seq=e.sequence.snapshot();events={x['event']:x['seconds'] for x in seq['events']};self.assertAlmostEqual(events['canard_contact_latched'],r+.2);self.assertAlmostEqual(events['tower_contact_latched'],r+.8)
  self.assertAlmostEqual(e.canard.trigger_at,r+.2);self.assertTrue(e.jettison.released);self.assertEqual(e.jettison.events[0]['origin'],'automatic_abort');self.assertIsNotNone(e.recovery.landing.main)
 def test_timer_supply_loss_inhibits_and_restoration_restarts(self):
  c=configuration()
  for ch in c['escape']['automatic_sequence']['channels'].values():ch['powered']=False
  p=SaturnFlight(c);advance(p,1.);self.assertTrue(p.escape.released);self.assertIsNone(p.escape.canard.deployed_at);self.assertFalse(p.escape.jettison.requested)
  p.set_abort_timer_power(2,True);advance(p,1.19);self.assertFalse(p.escape.canard.commanded);advance(p,1.4);self.assertIsNotNone(p.escape.canard.deployed_at);self.assertFalse(p.escape.jettison.requested);advance(p,2.);self.assertTrue(p.escape.jettison.released)
 def test_dead_initial_firing_power_cannot_actuate_attached_canards_or_tower(self):
  c=configuration()
  for ch in c['escape']['circuits'].values():ch['powered']=False
  p=SaturnFlight(c);advance(p,2.);self.assertTrue(p.escape.sequence.outputs['tower']);self.assertFalse(p.escape.released);self.assertIsNone(p.escape.canard.trigger_at);self.assertFalse(p.escape.jettison.requested)
 def test_competing_command_owners_rejected(self):
  c=configuration();c['escape']['tower_jettison']['simulated_crew_delay_s']=.8
  with self.assertRaises(ValueError):SaturnFlight(c)
  p=SaturnFlight(base());before=p.snapshot()
  with self.assertRaises(ValueError):p.set_abort_timer_power(1,True)
  self.assertEqual(p.snapshot(),before)
if __name__=='__main__':unittest.main()
