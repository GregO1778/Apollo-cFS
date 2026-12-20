import copy,math,unittest
from sps_tvc import SpsTvc,RAD_PER_COUNT
from csm_rcs_vehicle import CsmRcsVehicle
from test_csm_rcs_vehicle import configuration as vehicle_configuration,word
from test_sps_engine import configuration as engine_configuration

def configuration():
 a=dict(time_constant_s=.1,rate_limit_rad_s=1.,angle_limit_rad=.2,initial_rad=0.,provenance='Synthetic servo fixture')
 return dict(pitch_actuator=a,yaw_actuator=copy.deepcopy(a),signs=[1,1],initial_counts=[0,0],provenance='Synthetic installation')

class TvcTests(unittest.TestCase):
 def test_incremental_commands_signed_zero_and_counter_reset(self):
  p=SpsTvc(configuration());p.consume(0o12,0o2202)
  for v in (7,0o77774,0o77777,0):p.consume(0o172,v)
  p.consume(0o171,5);self.assertEqual(p.counts,[4,5]);self.assertEqual(p.pulses,[10,5])
  p.consume(0o12,0o2203);self.assertEqual(p.counts,[0,0]);p.consume(0o172,100);self.assertEqual(p.counts,[0,0])
  p.consume(0o12,0o2202);p.consume(0o172,10);p.consume(0o12,0o2200);self.assertEqual(p.counts,[0,0])
 def test_published_scale_servo_lag_and_authority(self):
  p=SpsTvc(configuration());p.consume(0o12,0o2202);p.consume(0o172,100)
  for _ in range(50):p.step(.02,True)
  self.assertAlmostEqual(p.actuators[0].angle,math.radians(100*85.41/3600)*(1-math.exp(-10)),places=13)
  a=p.actuators[0].angle;p.consume(0o172,20);p.step(.02,False);self.assertEqual(p.actuators[0].angle,a)
  p.consume(0o12,2);p.step(.02,True);self.assertEqual(p.actuators[0].angle,a)
 def test_rate_and_travel_limits_installation_sign(self):
  c=configuration();c['signs']=[-1,1];c['pitch_actuator']['rate_limit_rad_s']=.01;p=SpsTvc(c);p.consume(0o12,0o2202);p.consume(0o172,1000)
  p.step(.02,True);self.assertAlmostEqual(p.actuators[0].angle,-.0002)
  for _ in range(1100):p.step(.02,True)
  self.assertGreaterEqual(p.actuators[0].angle,-.2);self.assertLess(p.actuators[0].angle,-.1999)
 def test_original_channels_drive_vehicle_with_finite_fuel(self):
  c=vehicle_configuration();c['sps']=engine_configuration();c['sps']['tvc']=configuration();c['sps']['location_body_m']=[-2,0,0]
  p=CsmRcsVehicle(c)
  p.propagate([word(1,0,0o2202,0o12),word(2,0,100,0o172),word(3,0,0o10000,0o11)],20,1000)
  for _ in range(49):p.step(.02)
  self.assertGreater(p.sps.burned,0);self.assertLess(p.body.rate[1],0);self.assertGreater(p.sps.tvc.actuators[0].angle,0)
  self.assertAlmostEqual(p.snapshot()['mass_kg']+p.sps.burned,140,places=10)
 def test_bad_counter_delta_latches_vehicle_without_committing(self):
  c=vehicle_configuration();c['sps']=engine_configuration();c['sps']['tvc']=configuration();p=CsmRcsVehicle(c)
  p.consume(word(1,0,0o2202,0o12),1000);p.consume(word(2,0,16383,0o172),1000)
  before=p.sps.tvc.snapshot()
  with self.assertRaises(ValueError):p.consume(word(3,0,1,0o172),1000)
  self.assertEqual(p.sps.tvc.snapshot(),before);self.assertEqual(p.sequence,2)
if __name__=='__main__':unittest.main()
