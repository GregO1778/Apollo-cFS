import copy,math,unittest
from radar_electronics import RadarElectronics
from flight_radar import FlightRadar,FT,BEAMS,sample
from lunar_environment import RADIUS
from antenna_acquisition import AntennaAcquisition,angle,slew
from test_stage_acquisition import ACQUISITION

def electronics(**kw):return dict(sample_period_s=.02,latency_s=.04,max_age_s=.1,bias_counts={},scale_error={},noise_std_counts={},seed=42,provenance='Synthetic test fixture',**kw)
def antenna():return {**ACQUISITION,'dynamics':dict(slew_rate_deg_s=10,tracking_half_angle_deg=10,loss_seconds=.1,search_rate_deg_s=30,search_half_angle_deg=20)}
def samples(word):return [sample(i,word) for i in (1,2,4,5,6,7)]
class RadarResponseTests(unittest.TestCase):
 def test_delay_order_and_hold(self):
  e=RadarElectronics(electronics())
  self.assertFalse(any(s['good'] for s in e.update(0,samples(100))))
  e.update(.02,samples(200));out=e.update(.04,samples(300))
  self.assertEqual(out[0]['word'],100);self.assertEqual(e.snapshot()['delivered_sample_seconds'],0)
  self.assertEqual(e.update(.05,samples(400))[0]['word'],100)
  self.assertEqual(e.update(.06,samples(400))[0]['word'],200)
 def test_stale_measurement_invalid_after_gap(self):
  e=RadarElectronics(electronics());e.update(0,samples(100));e.update(.04,samples(200))
  self.assertFalse(any(s['good'] for s in e.update(1,samples(300))))
 def test_bias_scale_and_overflow(self):
  c=electronics();c.update(latency_s=0,bias_counts={'1':2,'2':32767},scale_error={'1':.1});e=RadarElectronics(c)
  out=e.update(0,samples(100));self.assertEqual(out[0]['word'],112);self.assertFalse(out[1]['good'])
 def test_noise_is_reproducible_and_not_advanced_by_same_time(self):
  c=electronics();c.update(latency_s=0,noise_std_counts={'1':4});a=RadarElectronics(c);b=RadarElectronics(c)
  for n in range(20):
   x=a.update(n*.02,samples(100));self.assertEqual(x,b.update(n*.02,samples(100)));self.assertEqual(x,a.update(n*.02,samples(200)))
 def test_output_mutation_cannot_change_held_sample(self):
  c=electronics();c['latency_s']=0;e=RadarElectronics(c);e.update(0,samples(100))[0]['word']=900
  self.assertEqual(e.update(0,samples(0))[0]['word'],100)
 def test_invalid_configuration_and_backward_time(self):
  for key,value in [('latency_s',-1),('max_age_s',.01),('sample_period_s',0),('seed',True),('noise_std_counts',{'1':-1}),('bias_counts',{'3':1}),('provenance','')]:
   c=electronics();c[key]=value
   with self.assertRaises(ValueError):RadarElectronics(c)
  e=RadarElectronics(electronics());e.update(1,samples(100));before=e.snapshot()
  with self.assertRaises(ValueError):e.update(.5,samples(100))
  self.assertEqual(before,e.snapshot())
 def test_rotating_surface_changes_ground_relative_doppler(self):
  omega=[0,.00001,0];p=[0,0,RADIUS+10000]
  r=FlightRadar({'surface_rotation_rad_s':omega});out={s['selection']:s for s in r.readings(p,[0,0,0],[1,0,0,0],RADIUS,0)}
  from radar_geometry import surface_range
  b=BEAMS[1][7];dist=surface_range(p,b,RADIUS);norm=math.hypot(*b);hit=[p[i]+dist*b[i]/norm for i in range(3)]
  ground=[omega[1]*hit[2],0,-omega[1]*hit[0]]
  expected=round(12288-sum(ground[i]*BEAMS[1][4][i] for i in range(3))/(-.644*FT))
  self.assertEqual(out[4]['word'],expected);self.assertNotEqual(expected,12288)
 def test_detachment_overrides_queued_good_returns(self):
  r=FlightRadar({'electronics':electronics()});p=[0,0,RADIUS+10000]
  r.readings(p,[0,0,0],[1,0,0,0],RADIUS,0);r.landing_available=False
  out=r.readings(p,[0,0,0],[1,0,0,0],RADIUS,.04)
  self.assertTrue(all(not s['good'] for s in out if s['selection'] in (4,5,6,7)))
 def test_servo_is_rate_limited_including_antipodal_direction(self):
  for target in ([0,1,0],[-1,0,0]):
   q=slew([1,0,0],target,math.radians(10));self.assertAlmostEqual(math.degrees(angle([1,0,0],q)),10)
 def test_tracking_hysteresis_does_not_mask_bad_data(self):
  a=AntennaAcquisition(antenna());a.update(0,[1,0,0],1000,True);self.assertTrue(a.update(.04,[1,0,0],1000,True))
  self.assertFalse(a.update(.05,[1,0,0],1000,False));self.assertTrue(a.locked)
  self.assertFalse(a.update(.16,[1,0,0],1000,False));self.assertFalse(a.locked)
 def test_search_never_slews_directly_to_hidden_target(self):
  a=AntennaAcquisition(antenna());b=AntennaAcquisition(antenna())
  for t in (0,.02,.04,.1):
   a.update(t,[0,1,0],1000,False);b.update(t,[0,0,1],1000,False)
   self.assertEqual(a.boresight,b.boresight)
 def test_tracking_follows_target_within_capture_cone(self):
  a=AntennaAcquisition(antenna());a.update(0,[1,0,0],1000,True)
  target=[math.cos(math.radians(4)),math.sin(math.radians(4)),0]
  a.update(.1,target,1000,True)
  self.assertAlmostEqual(math.degrees(angle([1,0,0],a.boresight)),1,places=8)

if __name__=='__main__':unittest.main()
