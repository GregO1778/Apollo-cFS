import copy,unittest
from saturn_downlink import SaturnDownlink,estimate
WORDS={s:{'thrust':2048} for s in ('SIC','SII','SIVB','IU')}
class DownlinkTests(unittest.TestCase):
 def run_for(self,p,seconds,position=None):
  position=position or [p.config['surface_radius_m']+300000.,0.,0.]
  for _ in range(round(seconds/.02)):p.advance(p.seconds+.02,position,WORDS)
 def test_quantized_payload_crc_delay_and_energy(self):
  c=estimate();c['ground_rotation_rad_s']=0.;p=SaturnDownlink(c);self.run_for(p,.02);self.assertEqual(p.received,0);self.run_for(p,.5)
  self.assertEqual(p.received,1);self.assertEqual(p.last_received['words'],WORDS);self.assertAlmostEqual(p.used_j,52.);self.assertAlmostEqual(p.used_j+p.battery_j,c['battery_j']);self.assertNotEqual(p.receive_digest,bytes(32))
 def test_horizon_loss_and_recovery(self):
  p=SaturnDownlink(estimate());self.run_for(p,.5,[-6700000.,0.,0.]);self.assertGreater(p.lost,0);self.assertEqual(p.received,0);self.run_for(p,1.5);self.assertGreater(p.received,0)
 def test_midframe_power_loss_crc_and_recovery(self):
  p=SaturnDownlink(estimate());self.run_for(p,.02);p.config['powered']=False;self.run_for(p,.5);self.assertEqual(p.lost,1);self.assertEqual(p.received,0);p.config['powered']=True;self.run_for(p,.6);p.pending['crc']^=1;self.run_for(p,.5);self.assertEqual(p.lost,2)
 def test_finite_energy_no_unpowered_send(self):
  c=estimate();c['battery_j']=1.;p=SaturnDownlink(c);self.run_for(p,.5);self.assertEqual(p.sent,0);self.assertEqual(p.battery_j,0);self.assertEqual(p.used_j,1.)
 def test_rotating_ground_and_range_loss(self):
  c=estimate();c['ground_rotation_rad_s']=1.;p=SaturnDownlink(c);self.assertTrue(p.geometry([6700000.,0.,0.],0)[1]);self.assertFalse(p.geometry([6700000.,0.,0.],3.14)[1]);self.run_for(p,.5,[1e12,0.,0.]);self.assertEqual(p.received,0);self.assertFalse(p.last_link['good'])
 def test_invalid_sample_atomic(self):
  p=SaturnDownlink(estimate());before=p.snapshot();w=copy.deepcopy(WORDS);w['IU']['thrust']=True
  with self.assertRaises(ValueError):p.advance(.02,[6700000.,0.,0.],w)
  self.assertEqual(before,p.snapshot())
 def test_real_plant_serialization_and_copy(self):
  from saturn_flight import SaturnFlight
  from saturn_flight_fixture import configuration
  from saturn_telemetry_calibration import estimate as calibration
  c=configuration();c['telemetry_calibration']=calibration();c['telemetry_downlink']=estimate(c['radius_m']);p=SaturnFlight(c)
  for _ in range(30):p.advance(p.seconds+.02)
  q=p._transaction_copy();q.advance(q.seconds+.02);self.assertGreater(q.telemetry_downlink.used_j,p.telemetry_downlink.used_j);self.assertTrue(p.snapshot()['telemetry_calibration']['rf_transport_connected']);self.assertGreater(p.telemetry_downlink.received,0)
if __name__=='__main__':unittest.main()
