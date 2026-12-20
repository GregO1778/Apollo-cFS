import copy,unittest
from flight_radar import FlightRadar,FT
from lunar_environment import RADIUS
from test_radar_tracking_electronics import configuration
from test_rendezvous_receiver import config
from test_radar_antenna_control import state

def radar():
 r=FlightRadar(dict(target_position_m=[0,0,RADIUS+20000],rendezvous_acquisition=configuration(),rendezvous_receiver=config()))
 r.bind_lgc(state(auto=True));return r

def step(r,i):
 return {s['selection']:s for s in r.readings([0,0,RADIUS+10000],[0,0,0],[1,0,0,0],RADIUS,i*.02,body_rate=[0,0,0])}
class CoupledReceiverTests(unittest.TestCase):
 def test_observed_phase_and_frequency_errors_reach_original_words(self):
  r=radar();r.set_rendezvous_receiver_faults(phase_errors=[0,0,.009],frequency_error=65.)
  for i in range(121):samples=step(r,i)
  self.assertTrue(samples[1]['good']);self.assertTrue(samples[2]['good'])
  self.assertEqual(samples[1]['word'],round((10000+.009*299792458/(2*204800))/(9.38*FT)))
  self.assertEqual(samples[2]['word'],round(17000+1/(.6278*FT)))
  self.assertNotEqual(samples[1]['word'],round(10000/(9.38*FT)))
 def test_tone_loss_inhibits_shared_data_good_and_recovery_waits(self):
  r=radar()
  for i in range(10):s=step(r,i)
  self.assertTrue(s[1]['good']);r.set_rendezvous_receiver_faults(tone_valid=[True,False,True]);s=step(r,10)
  self.assertFalse(s[1]['good']);self.assertFalse(s[2]['good'])
  r.set_rendezvous_receiver_faults(tone_valid=[True]*3);self.assertFalse(step(r,11)[1]['good']);step(r,12);self.assertTrue(step(r,13)[1]['good'])
 def test_power_off_never_delivers_stale_receiver_measurement(self):
  r=radar()
  for i in range(10):step(r,i)
  r.set_rendezvous_hardware(.18,powered=False);s=step(r,10);self.assertFalse(s[1]['good']);self.assertIsNone(r.receiver.state['range_m'])
  r.set_rendezvous_hardware(.2,powered=True);self.assertFalse(step(r,11)[1]['good'])
  for i in range(12,21):s=step(r,i)
  self.assertTrue(s[1]['good'])
 def test_invalid_fault_update_is_transactional(self):
  r=radar();old=copy.deepcopy(r.receiver_faults)
  with self.assertRaises(ValueError):r.set_rendezvous_receiver_faults(phase_errors=[.1,0,0],tone_valid=[True,1,True])
  self.assertEqual(old,r.receiver_faults)
 def test_receiver_requires_complete_hardware_chain(self):
  with self.assertRaises(ValueError):FlightRadar(dict(target_position_m=[0,0,RADIUS+20000],rendezvous_receiver=config()))
if __name__=='__main__':unittest.main()
