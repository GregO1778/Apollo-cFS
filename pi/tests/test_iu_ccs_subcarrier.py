import unittest
from saturn_downlink import SaturnDownlink,estimate
from test_iu_antenna_switch import advance

def config():
 c=estimate();c['ground_rotation_rad_s']=0.;c['ccs_subcarrier']=dict(failed_inhibit=False,stuck_inhibited=False,provenance='AS512 IU112 CCS TM oscillator inhibit; estimated latched powered contact; this transport is explicitly CCS, not separate PCM');return c
class CcsTests(unittest.TestCase):
 def test_inhibit_prevents_data_but_not_carrier_energy(self):
  p=SaturnDownlink(config());advance(p,1.);self.assertGreater(p.received,0)
  before=p.received;energy=p.used_j;p.command(0o112,p.seconds);advance(p,2.)
  self.assertEqual(p.received,before);self.assertGreater(p.used_j,energy);self.assertTrue(p.last_link['powered']);self.assertGreater(p.lost,0)
 def test_inflight_inhibit_invalidates_pending_frame(self):
  p=SaturnDownlink(config());advance(p,.02);self.assertTrue(p.pending['good']);p.command(0o112,p.seconds);self.assertFalse(p.pending['good'])
  advance(p,.5);self.assertEqual(p.received,0);self.assertEqual(p.lost,1)
 def test_failed_inhibit_stuck_contact_and_power_loss(self):
  c=config();c['ccs_subcarrier']['failed_inhibit']=True;p=SaturnDownlink(c);p.command(0o112,0);advance(p,1.);self.assertGreater(p.received,0)
  c=config();c['ccs_subcarrier']['stuck_inhibited']=True;p=SaturnDownlink(c);advance(p,1.);self.assertEqual(p.received,0)
  p=SaturnDownlink(config());p.config['powered']=False;p.command(0o112,0);p.config['powered']=True;advance(p,1.);self.assertGreater(p.received,0)
 def test_separate_pcm_not_inhibited_and_invalid_time_atomic(self):
  p=SaturnDownlink(estimate());self.assertFalse(p.command(0o112,0));advance(p,1.);self.assertGreater(p.received,0)
  p=SaturnDownlink(config());before=p.snapshot()
  for t in (True,-1,.01,float('nan')):
   with self.assertRaises(ValueError):p.command(0o112,t)
   self.assertEqual(p.snapshot(),before)
if __name__=='__main__':unittest.main()
