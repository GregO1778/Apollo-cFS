import copy,math,unittest
from radar_tracking_electronics import TrackingElectronics
from antenna_acquisition import AntennaAcquisition
from antenna_gimbal import AntennaGimbal
from reference_frames import rotate
import test_radar_antenna_control as control_fixture
import test_antenna_signal as signal_fixture

def electronics():
 return dict(beamwidth_deg=4.,feed_squint_deg=1.,ratio_time_constant_s=.04,rate_gain_deg_s=[12.,12.],gyro_time_constant_s=.02,gyro_bias_rad_s=[0.,0.,0.],gyro_scale_ppm=[0.,0.,0.],warmup_seconds=.04,provenance='Explicit engineering estimate; not LM-12 measured response')
def configuration():
 g=control_fixture.gimbal().config;g['initial_angles_deg']=[0.,0.]
 return dict(boresight_body=[0.,0.,1.],capture_half_angle_deg=5.,acquisition_seconds=.04,maximum_range_m=100000.,calibration_source='Engineering bench',signal=signal_fixture.signal(),gimbal=g,lgc_control=control_fixture.control(),tracking_electronics=electronics(),dynamics=dict(slew_rate_deg_s=15.,tracking_half_angle_deg=10.,loss_seconds=.04,search_rate_deg_s=0.,search_half_angle_deg=0.))
def los(s,t=0.):
 s,t=map(math.radians,(s,t));return [math.sin(s)*math.cos(t),-math.sin(t),math.cos(s)*math.cos(t)]

class ElectronicsTests(unittest.TestCase):
 def test_difference_sum_matches_independent_four_feed_voltages(self):
  g=control_fixture.gimbal()
  for shaft in (-2.,-.5,0.,.5,2.):
   for trunnion in (-1.,0.,1.):
    e=TrackingElectronics(electronics());e.measure(0,g,los(shaft,trunnion),[0,0,0],True)
    # Orthogonal projected errors differ from gimbal angles away from boresight.
    v=los(shaft,trunnion);angles=[math.degrees(math.atan2(v[0],v[2])),math.degrees(math.atan2(-v[1],v[2]))]
    feeds={(i,j):math.exp(-2*math.log(2)*((angles[0]-i)**2+(angles[1]-j)**2)/16) for i in (-1,1) for j in (-1,1)}
    total=sum(feeds.values());expected=[sum(v*(i if axis==0 else j) for (i,j),v in feeds.items())/total for axis in (0,1)]
    for a,b in zip(e.raw_ratios,expected):self.assertAlmostEqual(a,b,places=14)
 def test_filter_and_gyro_follow_independent_exponential(self):
  g=control_fixture.gimbal();e=TrackingElectronics(electronics());v=los(1);e.measure(0,g,v,[.01,-.02,.03],True)
  for i in range(1,51):e.measure(i*.02,g,v,[.01,-.02,.03],True)
  for measured,raw in zip(e.ratios,e.raw_ratios):self.assertAlmostEqual(measured,raw*(1-math.exp(-1/.04)),places=13)
  for measured,raw in zip(e.gyro,[.01,-.02,.03]):self.assertAlmostEqual(measured,raw*(1-math.exp(-1/.02)),places=14)
 def test_mount_bias_and_scale_are_applied_in_instrument_axes(self):
  g=control_fixture.gimbal();g.mount=[math.sqrt(.5),0,0,math.sqrt(.5)]
  c=electronics();c.update(gyro_bias_rad_s=[.001,.002,.003],gyro_scale_ppm=[100,-200,300]);e=TrackingElectronics(c)
  e.measure(0,g,[0,0,1],[.1,.2,.3],True);r=e.measure(.02,g,[0,0,1],[.1,.2,.3],True)
  expected=[.2*1.0001+.001,-.1*.9998+.002,.3*1.0003+.003];a=1-math.exp(-1)
  self.assertAlmostEqual(r['measured_body_rate_rad_s'][0],-expected[1]*a)
  self.assertAlmostEqual(r['measured_body_rate_rad_s'][1],expected[0]*a)
  self.assertAlmostEqual(r['measured_body_rate_rad_s'][2],expected[2]*a)
 def test_power_loss_discards_filter_and_requires_new_warmup(self):
  e=TrackingElectronics(electronics());g=control_fixture.gimbal()
  for i in range(6):e.measure(i*.02,g,los(1),[.1,0,0],True)
  self.assertTrue(e.ready);e.set_hardware(.1,powered=False)
  r=e.measure(.12,g,los(1),[.1,0,0],True);self.assertFalse(r['ready']);self.assertEqual(e.ratios,[0,0]);self.assertEqual(e.gyro,[0,0,0])
  e.set_hardware(.12,powered=True);self.assertFalse(e.measure(.14,g,los(1),[.1,0,0],True)['ready']);self.assertTrue(e.measure(.16,g,los(1),[.1,0,0],True)['ready'])
 def test_failed_gyro_invalidates_all_tracking_and_recovery_is_explicit(self):
  e=TrackingElectronics(electronics());g=control_fixture.gimbal()
  for i in range(4):e.measure(i*.02,g,los(1),[.1,0,0],True)
  e.set_hardware(.06,failed_axes=[True,False,False]);r=e.measure(.08,g,los(1),[.1,0,0],True)
  self.assertFalse(r['ready']);self.assertEqual(r['tracking_rates_deg_s'],[0,0]);self.assertEqual(e.gyro[0],0)
  e.set_hardware(.08,failed_axes=[False]*3);self.assertFalse(e.measure(.1,g,los(1),[.1,0,0],True)['ready']);self.assertTrue(e.measure(.12,g,los(1),[.1,0,0],True)['ready'])
 def test_weak_or_rear_signal_never_commands_tracking(self):
  for good,v in [(False,los(1)),(True,[0,0,-1])]:
   e=TrackingElectronics(electronics());g=control_fixture.gimbal()
   for i in range(5):r=e.measure(i*.02,g,v,[0,0,0],good)
   self.assertEqual(r['tracking_rates_deg_s'],[0,0]);self.assertEqual(e.raw_ratios,[0,0])
 def test_invalid_inputs_leave_state_unchanged(self):
  e=TrackingElectronics(electronics());g=control_fixture.gimbal();e.measure(0,g,los(1),[0,0,0],True);before=e.snapshot()
  for time,v,rate,good in [(-1,los(1),[0,0,0],True),(.03,los(1),[0,0,0],True),(.02,[0,0,0],[0,0,0],True),(.02,los(1),[True,0,0],True),(.02,los(1),[0,0,0],1)]:
   with self.assertRaises(ValueError):e.measure(time,g,v,rate,good)
   self.assertEqual(e.snapshot(),before)
 def test_configuration_requires_declared_parameters(self):
  for key,value in [('warmup_seconds',True),('gyro_time_constant_s',0),('feed_squint_deg',float('nan')),('rate_gain_deg_s',[0,1]),('provenance','')]:
   c=electronics();c[key]=value
   with self.assertRaises(ValueError):TrackingElectronics(c)

class CouplingTests(unittest.TestCase):
 def test_monopulse_acquires_and_tracks_without_truth_position_servo(self):
  a=AntennaAcquisition(configuration());a.control.bind(control_fixture.state(auto=True));target=los(1.,.5)
  a.gimbal.step=lambda *args:(_ for _ in ()).throw(AssertionError('ideal target servo must not be used'))
  for i in range(501):good=a.update(i*.02,target,1000.,True,body_rate=[0,0,0])
  self.assertTrue(good);self.assertLess(a.error_deg,.01);self.assertFalse(a.snapshot()['flight_calibration_verified'])
 def test_hidden_signal_does_not_drive_target_pointing(self):
  a=AntennaAcquisition(configuration());a.control.bind(control_fixture.state(auto=True))
  for i in range(50):self.assertFalse(a.update(i*.02,los(1),1000.,False,body_rate=[0,0,0]))
  self.assertEqual(a.gimbal.angles,[0,0])
 def test_designation_uses_original_counter_rates_before_auto_enable(self):
  a=AntennaAcquisition(configuration());a.control.bind(control_fixture.state(error=(100,0),auto=False))
  for i in range(51):self.assertFalse(a.update(i*.02,los(-1),1000.,True,body_rate=[0,0,0]))
  self.assertGreater(a.gimbal.angles[0],1.)
 def test_loss_and_reacquisition_need_new_dwell(self):
  a=AntennaAcquisition(configuration());a.control.bind(control_fixture.state(auto=True))
  for i in range(6):good=a.update(i*.02,los(0),1000.,True,body_rate=[0,0,0])
  self.assertTrue(good)
  for i in range(6,10):self.assertFalse(a.update(i*.02,los(0),1000.,False,body_rate=[0,0,0]))
  self.assertFalse(a.locked);self.assertFalse(a.update(.2,los(0),1000.,True,body_rate=[0,0,0]));a.update(.22,los(0),1000.,True,body_rate=[0,0,0]);self.assertTrue(a.update(.24,los(0),1000.,True,body_rate=[0,0,0]))
 def test_unpowered_coast_has_no_stabilization_or_drive(self):
  a=AntennaAcquisition(configuration());a.control.bind(control_fixture.state(auto=True));a.update(0,los(0),1000.,True,body_rate=[0,0,0]);a.gimbal.rate=[1.,-2.];a.electronics.set_hardware(0,powered=False)
  self.assertFalse(a.update(.02,los(2),1000.,True,body_rate=[1,2,3]));self.assertEqual(a.gimbal.angles,[.02,-.04]);self.assertEqual(a.gimbal.rate,[1.,-2.])
 def test_singularity_rolls_back_electronics_and_acquisition(self):
  a=AntennaAcquisition(configuration());a.control.bind(control_fixture.state(auto=True));a.update(0,los(0),1000.,True,body_rate=[0,0,0]);a.gimbal.angles=[0,90];before=copy.deepcopy(a.snapshot())
  with self.assertRaisesRegex(ValueError,'singularity'):a.update(.02,los(0),1000.,True,body_rate=[0,0,0])
  self.assertEqual(a.snapshot(),before)
 def test_radar_supply_inhibits_resolver_without_banking_pulses(self):
  from flight_radar import FlightRadar
  from lunar_environment import RADIUS
  radar=FlightRadar(dict(target_position_m=[1000,0,RADIUS+100],rendezvous_acquisition=configuration()))
  radar.bind_lgc(control_fixture.state());radar.acquisition.gimbal.angles=[10,10]
  radar.resolver_feedback(0);radar.set_rendezvous_hardware(0,powered=False)
  self.assertEqual(radar.resolver_feedback(.02),[0,0]);self.assertFalse(radar.acquisition.valid)
  radar.set_rendezvous_hardware(.02,powered=True)
  self.assertEqual(radar.resolver_feedback(.04),[128,128])
  self.assertEqual(radar.resolver_feedback(.04),[0,0])
if __name__=='__main__':unittest.main()
