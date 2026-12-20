import copy,unittest
from saturn_downlink import SaturnDownlink,estimate
from test_saturn_downlink import WORDS

def config():
 c=estimate();c['ground_rotation_rad_s']=0.
 c['antenna_switch']=dict(initial='omni',eirp_dbm=dict(high=40.,low=-100.,omni=-110.),failed_paths=[],provenance='Synthetic link-margin fixtures; source IU072/052/007 identities, no recovered flight EIRPs')
 return c

def advance(p,duration):
 for _ in range(round(duration/.02)):p.advance(p.seconds+.02,[p.config['surface_radius_m']+300000.,0,0],WORDS)

class IuAntennaTests(unittest.TestCase):
 def test_switch_changes_received_power_and_delivery(self):
  p=SaturnDownlink(config());advance(p,.5);self.assertEqual(p.received,0)
  weak=p.last_link['received_power_dbm'];p.command(0o72,p.seconds);advance(p,1.5)
  self.assertGreater(p.received,0);self.assertAlmostEqual(p.last_link['received_power_dbm']-weak,150.)
  before=p.received;p.command(0o52,p.seconds);advance(p,2.)
  self.assertEqual(p.received,before);self.assertEqual(p.antenna,'low')
  p.command(0o7,p.seconds);self.assertEqual(p.antenna,'omni')
  self.assertAlmostEqual(p.used_j+p.battery_j,p.config['battery_j'],places=7)
 def test_failed_path_blocks_delivery_but_consumes_supply(self):
  c=config();c['antenna_switch']['failed_paths']=['high'];p=SaturnDownlink(c);p.command(0o72,0);advance(p,1.)
  self.assertEqual(p.received,0);self.assertGreater(p.lost,0);self.assertGreater(p.used_j,0)
 def test_midframe_switch_loss_cannot_be_repaired_by_later_good_link(self):
  p=SaturnDownlink(config());p.command(0o72,0);advance(p,.02);self.assertIsNotNone(p.pending)
  p.command(0o52,p.seconds);advance(p,.02);p.command(0o72,p.seconds);advance(p,.5)
  self.assertEqual(p.received,0);self.assertEqual(p.lost,1)
 def test_unpowered_command_not_replayed_and_unconfigured_not_claimed(self):
  p=SaturnDownlink(config());p.config['powered']=False;p.command(0o72,0);p.config['powered']=True
  self.assertEqual(p.antenna,'omni');self.assertFalse(SaturnDownlink(estimate()).command(0o72,0))
 def test_invalid_command_is_atomic(self):
  p=SaturnDownlink(config());before=p.snapshot()
  for t in (True,-1,.01,float('nan')):
   with self.assertRaises(ValueError):p.command(0o72,t)
   self.assertEqual(p.snapshot(),before)
  for key,value in [('initial','unknown'),('failed_paths',['high','high']),('eirp_dbm',{'high':40.})]:
   c=config();c['antenna_switch'][key]=value
   with self.assertRaises(ValueError):SaturnDownlink(c)
 def test_integrated_original_stage_address_selects_radio(self):
  from saturn_flight import SaturnFlight
  from saturn_flight_fixture import configuration
  from saturn_telemetry_calibration import estimate as calibration
  c=configuration();c['telemetry_calibration']=calibration();c['telemetry_downlink']=config()
  c['telemetry_downlink']['ground_position_m']=[c['radius_m']+10,0,0];c['telemetry_downlink']['surface_radius_m']=c['radius_m']
  p=SaturnFlight(c);p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o72))
  for _ in range(30):p.advance(p.seconds+.02)
  self.assertEqual(p.telemetry_downlink.antenna,'high');self.assertGreater(p.telemetry_downlink.received,0)

if __name__=='__main__':unittest.main()
