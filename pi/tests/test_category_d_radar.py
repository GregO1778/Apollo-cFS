import copy,math,unittest
from antenna_gimbal import AntennaGimbal
from antenna_pattern import AntennaPattern
from antenna_acquisition import AntennaAcquisition
from transponder_link import TransponderLink
from flight_radar import FlightRadar,FT
from lunar_environment import RADIUS,LunarEnvironment
from reference_frames import rotate
from test_antenna_signal import signal,acquisition

def pattern():
 return dict(angle_deg=[0,10,30,60,180],relative_gain_db=[0,-20,-10,-40,-100],provenance='Synthetic lobe/null response')
def gimbal():
 return dict(mount_to_body=[1,0,0,0],initial_angles_deg=[0,0],limits_deg=[[-80,80],[-60,60]],maximum_rate_deg_s=[10,10],maximum_acceleration_deg_s2=[20,20],natural_frequency_hz=[2,2],damping_ratio=[1,1],provenance='Synthetic servo response')
def transponder():
 u=signal();u.update(transponder_eirp_dbm=30,receiver_gain_dbi=0,beamwidth_deg=20)
 return dict(uplink=u,target_pattern=pattern(),reply_eirp_dbm=0,powered=True,provenance='Synthetic cooperative link')
def coupled():
 c=acquisition();c['transponder']=transponder();return c

class CategoryDRadarTests(unittest.TestCase):
 def test_pattern_interpolates_lobes_and_nulls(self):
  p=AntennaPattern(pattern());self.assertEqual(p.loss(20),15);self.assertEqual(p.loss(30),10)
 def test_incomplete_pattern_cannot_extrapolate(self):
  c=pattern();c['angle_deg'][-1]=179
  with self.assertRaises(ValueError):AntennaPattern(c)
 def test_two_axis_forward_kinematics(self):
  g=AntennaGimbal(gimbal())
  for angles,expected in [([90,0],[1,0,0]),([0,90],[0,-1,0]),([0,0],[0,0,1])]:
   for x,y in zip(g.direction(angles),expected):self.assertAlmostEqual(x,y,places=12)
 def test_inverse_selects_nearby_equivalent_angles(self):
  c=gimbal();c['limits_deg']=[[-360,360],[-180,180]];c['initial_angles_deg']=[350,0];g=AntennaGimbal(c)
  self.assertAlmostEqual(g.target_angles(g.direction([355,0]))[0],355)
 def test_servo_rate_acceleration_and_hard_stops(self):
  g=AntennaGimbal(gimbal());g.step(.02,[1,0,0])
  self.assertLessEqual(g.rate[0],.40000001)
  for _ in range(600):g.step(.02,[1,0,0]);self.assertLessEqual(abs(g.rate[0]),10)
  self.assertLessEqual(g.angles[0],80);self.assertGreater(g.angles[0],79.9)
 def test_invalid_mechanics_rejected(self):
  c=gimbal();c['initial_angles_deg']=[81,0]
  with self.assertRaises(ValueError):AntennaGimbal(c)
  c=gimbal();c['natural_frequency_hz']=[0,1]
  with self.assertRaises(ValueError):AntennaGimbal(c)
 def test_power_and_uplink_gate_strong_downlink(self):
  c=coupled();c['transponder']['uplink']['transponder_eirp_dbm']=-200
  a=AntennaAcquisition(c)
  a.update(0,[1,0,0],1000,True,0)
  self.assertFalse(a.update(.1,[1,0,0],1000,True,0))
  self.assertFalse(a.snapshot()['transponder']['reply_available'])
  c=coupled();c['transponder']['powered']=False;a=AntennaAcquisition(c)
  self.assertFalse(a.update(0,[1,0,0],1000,True,0))
 def test_target_pattern_applies_on_both_legs(self):
  l=TransponderLink(transponder());a=l.evaluate(1000,0,0);b=l.evaluate(1000,0,10)
  self.assertAlmostEqual(a['uplink']['received_power_dbm']-b['uplink']['received_power_dbm'],20)
  self.assertAlmostEqual(a['reply_eirp_dbm']-b['reply_eirp_dbm'],20)
 def test_cooperative_reacquisition_and_missing_orientation(self):
  a=AntennaAcquisition(coupled())
  with self.assertRaises(ValueError):a.update(0,[1,0,0],1000,True)
  a.update(0,[1,0,0],1000,True,0);self.assertTrue(a.update(.04,[1,0,0],1000,True,0))
  self.assertFalse(a.update(.06,[1,0,0],1000,True,180))
  self.assertFalse(a.update(.08,[1,0,0],1000,True,0))
  self.assertTrue(a.update(.12,[1,0,0],1000,True,0))
 def test_mechanical_acquisition_does_not_chase_hidden_target(self):
  c=acquisition();c['boresight_body']=[0,0,1];c['gimbal']=gimbal()
  c['dynamics']=dict(slew_rate_deg_s=10,tracking_half_angle_deg=10,loss_seconds=0,search_rate_deg_s=0,search_half_angle_deg=0)
  a=AntennaAcquisition(c);b=AntennaAcquisition(c)
  for t in (0,.02,.04):
   a.update(t,[1,0,0],1000,False);b.update(t,[0,1,0],1000,False)
   self.assertEqual(a.snapshot()['gimbal'],b.snapshot()['gimbal'])
 def test_rotating_rr_aperture_changes_doppler(self):
  p=[0,0,RADIUS+1000];r=FlightRadar(dict(target_position_m=[1000,10,p[2]],rendezvous_aperture_body_m=[0,10,0]))
  words={s['selection']:s for s in r.readings(p,[0,0,0],[1,0,0,0],RADIUS,0,[0,0,.1])}
  self.assertEqual(words[2]['word'],round(17000-1/(.6278*FT)))
  self.assertEqual(words[1]['word'],round(1000/(9.38*FT)))
 def test_apertures_require_rates_and_preserve_world_position_at_release(self):
  r=FlightRadar(dict(rendezvous_aperture_body_m=[0,1,0]))
  with self.assertRaises(ValueError):r.readings([0,0,RADIUS+1000],[0,0,0],[1,0,0,0],RADIUS,0)
  from test_rigid_body import fixture
  c=fixture();c['radar']=dict(rendezvous_aperture_body_m=[1,2,3])
  e=LunarEnvironment(c);before=[x+y for x,y in zip(e.position,rotate(e.attitude,e.radar.rendezvous_aperture))]
  e.separate();after=[x+y for x,y in zip(e.position,rotate(e.attitude,e.radar.rendezvous_aperture))]
  for x,y in zip(before,after):self.assertAlmostEqual(x,y,places=8)
if __name__=='__main__':unittest.main()
