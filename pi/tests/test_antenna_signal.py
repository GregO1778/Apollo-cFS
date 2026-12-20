import copy,math,unittest
from antenna_signal import AntennaSignal
from antenna_acquisition import AntennaAcquisition
from flight_radar import FlightRadar
from lunar_environment import RADIUS

def signal():
 return dict(frequency_hz=9792e6,transponder_eirp_dbm=0,receiver_gain_dbi=32,noise_figure_db=10,noise_temperature_k=290,bandwidth_hz=1000,minimum_signal_dbm=-122,acquire_snr_db=10,track_snr_db=7,beamwidth_deg=4,loss_db=0,minimum_range_m=24.384,provenance='Synthetic EIRP, bandwidth and thresholds; nominal NASA receiver')
def acquisition():
 return dict(boresight_body=[1,0,0],capture_half_angle_deg=10,acquisition_seconds=.04,maximum_range_m=750060,calibration_source='Synthetic test',signal=signal())

class SignalTests(unittest.TestCase):
 def test_inverse_square_and_half_power(self):
  s=AntennaSignal(signal());a=s.evaluate(1000,0,False);b=s.evaluate(2000,0,False);c=s.evaluate(1000,2,False)
  self.assertAlmostEqual(a['received_power_dbm']-b['received_power_dbm'],20*math.log10(2),places=10)
  self.assertAlmostEqual(a['received_power_dbm']-c['received_power_dbm'],3,places=10)
 def test_noise_matches_thermal_reference(self):
  s=AntennaSignal(signal()).evaluate(1000,0,False)
  self.assertAlmostEqual(s['noise_power_dbm'],10*math.log10(1.380649e-23*290*1000)+30+10,places=10)
 def test_snr_hysteresis(self):
  c=signal();c['acquire_snr_db']=100;c['track_snr_db']=-100
  s=AntennaSignal(c)
  self.assertFalse(s.evaluate(1000,0,False)['good'])
  self.assertTrue(s.evaluate(1000,0,True)['good'])
 def test_range_and_sensitivity(self):
  s=AntennaSignal(signal())
  self.assertFalse(s.evaluate(1,0,False)['good'])
  self.assertFalse(s.evaluate(1e9,0,False)['good'])
 def test_config_validation(self):
  for key,value in [('bandwidth_hz',0),('noise_figure_db',-1),('frequency_hz',float('nan')),('track_snr_db',11),('provenance','')]:
   c=signal();c[key]=value
   with self.assertRaises(ValueError):AntennaSignal(c)
 def test_acquisition_loses_weak_signal_and_reacquires(self):
  a=AntennaAcquisition(acquisition())
  self.assertFalse(a.update(0,[1,0,0],1000,True))
  self.assertTrue(a.update(.04,[1,0,0],1000,True))
  self.assertFalse(a.update(.06,[1,0,0],700000,True))
  self.assertFalse(a.update(.08,[1,0,0],1000,True))
  self.assertTrue(a.update(.12,[1,0,0],1000,True))
  self.assertIn('signal',a.snapshot())
 def test_weak_return_invalidates_both_radar_words(self):
  radar=FlightRadar(dict(target_position_m=[700000,0,RADIUS+10000],rendezvous_acquisition=acquisition()))
  words=radar.readings([0,0,RADIUS+10000],[0,0,0],[1,0,0,0],RADIUS,0)
  self.assertTrue(all(not s['good'] for s in words if s['selection'] in (1,2)))
 def test_weak_signal_cannot_drive_target_directed_tracking(self):
  c=acquisition();c['capture_half_angle_deg']=20
  c['dynamics']=dict(slew_rate_deg_s=90,tracking_half_angle_deg=20,loss_seconds=0,search_rate_deg_s=0,search_half_angle_deg=0)
  a=AntennaAcquisition(c);los=[math.cos(.1),math.sin(.1),0]
  a.update(0,los,700000,True);a.update(1,los,700000,True)
  self.assertEqual(a.boresight,[1,0,0])
 def test_legacy_profile_unchanged(self):
  c=acquisition();del c['signal'];a=AntennaAcquisition(c)
  a.update(0,[1,0,0],700000,True)
  self.assertTrue(a.update(.04,[1,0,0],700000,True))
  self.assertNotIn('signal',a.snapshot())
if __name__=='__main__':unittest.main()
