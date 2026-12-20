import copy,math,unittest
from imu_fine_torquer import ImuFineTorquer
from reference_frames import rotate
from lunar_environment import LunarEnvironment
from csm_navigation import CsmNavigation
from gravity_field import GravityField
from lm_flight_coupling import propagate_outputs

def config():return dict(radians_per_pulse=[1e-5]*3,provenance='Explicit instrument scale fixture',response=dict(lag_s=.1,maximum_rate_rad_s=.001,provenance='Engineering response estimate, not flight calibration'))
def pulse(axis,sign=1):return 0o4000|((axis+1)<<12)|(0o40000 if sign<0 else 0)|1
class ResponseTests(unittest.TestCase):
 def test_analytic_response_and_partition_independence(self):
  a=ImuFineTorquer(config());b=ImuFineTorquer(config());q=[1,0,0,0]
  for t in (a,b):
   for _ in range(50):self.assertEqual(t.apply(q,pulse(0)),q)
  x=a.step(q,.8);y=q
  for _ in range(80):y=b.step(y,.01)
  # 0.4 s saturated, then 0.4 s exponential decay of the last 0.0001 rad.
  angle=.0005-.0001*math.exp(-4)
  self.assertAlmostEqual(x[0],math.cos(angle/2),places=15);self.assertAlmostEqual(x[1],math.sin(angle/2),places=15)
  for u,v in zip(x,y):self.assertAlmostEqual(u,v,places=14)
  self.assertAlmostEqual(a.pending[0],.0005-angle,places=15)
 def test_power_loss_discards_pending_and_never_replays(self):
  t=ImuFineTorquer(config());q=t.apply([1,0,0,0],pulse(1));q=t.step(q,.01);before=q[:];pending=t.pending[1]
  t.set_hardware(powered=False);self.assertEqual(t.pending,[0,0,0]);self.assertEqual(t.discarded_angle[1],pending)
  self.assertEqual(t.apply(q,pulse(1)),q);self.assertEqual(t.rejected_pulses,[0,1,0]);self.assertEqual(t.step(q,1),q)
  t.set_hardware(powered=True);self.assertEqual(t.step(q,1),before)
 def test_failed_axis_is_isolated_and_invalid_change_atomic(self):
  t=ImuFineTorquer(config());t.set_hardware(failed_axes=[1]);q=[1,0,0,0]
  for i in range(3):t.apply(q,pulse(i))
  self.assertEqual(t.pending,[1e-5,0,1e-5]);before=t.snapshot()
  for bad in ([True],[3],[1,1]):
   with self.assertRaises(ValueError):t.set_hardware(powered=False,failed_axes=bad)
   self.assertEqual(t.snapshot(),before)
 def test_lm_sensor_and_platform_follow_timed_response(self):
  m=LunarEnvironment(dict(imu_fine_torquer=config()));body=m.attitude[:]
  propagate_outputs(m,{},[dict(address=0o177,value=pulse(0),cycle=10)],0,20,1000)
  angle=1e-5*(1-math.exp(-.01/.1))
  self.assertAlmostEqual(m.stable[1],math.sin(angle/2),places=15);self.assertEqual(m.attitude,body)
  self.assertAlmostEqual(m.imu_fine_torquer.pending[0],1e-5-angle,places=15)
 def test_cm_sensor_uses_midpoint_torque_and_preserves_vehicle(self):
  c=dict(stable_to_inertial=[1,0,0,0],imu_to_body=[1,0,0,0],location_body_m=[0,0,0],calibration={},fine_torquer=config(),provenance='Synthetic test geometry')
  m=CsmNavigation(c);m.consume(0o177,pulse(0));body=[1,0,0,0]
  m.measure(.02,[100,0,0],body,[0,0,0],[0,0,0],[0,0,1],GravityField(1,1))
  midpoint=1e-5*(1-math.exp(-.01/.1));end=1e-5*(1-math.exp(-.02/.1))
  self.assertAlmostEqual(m.last_force[1],math.sin(midpoint),places=15);self.assertAlmostEqual(m.stable[1],math.sin(end/2),places=15);self.assertEqual(body,[1,0,0,0])
 def test_signed_cancellation_and_rotated_mount(self):
  t=ImuFineTorquer(config());q=[math.sqrt(.5),0,0,math.sqrt(.5)]
  t.apply(q,pulse(0));t.apply(q,pulse(0,-1));self.assertEqual(t.step(q,.1),q)
  t.apply(q,pulse(0));r=t.step(q,.1);v=rotate(r,[0,0,1]);self.assertGreater(v[0],0);self.assertAlmostEqual(v[1],0,places=15)
 def test_real_guidance_supply_couples_outage_and_recovery(self):
  import test_guidance_power_coast as fixture
  m=fixture.GuidanceCoastTests().model();m.imu_fine_torquer=ImuFineTorquer(config());m.stable=m.imu_fine_torquer.apply(m.stable,pulse(0))
  m.isolate_guidance_power();self.assertFalse(m.imu_fine_torquer.powered);self.assertEqual(m.imu_fine_torquer.pending,[0,0,0])
  m.coast_without_guidance(.02);m.energize_quarantined_supply();self.assertTrue(m.imu_fine_torquer.powered)
  self.assertEqual(m.imu_fine_torquer.pending,[0,0,0]);self.assertFalse(m.guidance_quarantine['navigation_valid'])
  self.assertFalse(m.guidance_quarantine['automatic_restart_permitted'])
 def test_staged_transaction_keeps_each_timed_pulse_on_current_actuator(self):
  import test_guidance_power_coast as fixture
  from test_propulsion_separation import state
  m=fixture.GuidanceCoastTests().model();m.imu_fine_torquer=ImuFineTorquer(config());q=m.stable[:]
  current=state(False);current['channel12']=0
  frames=[dict(address=0o177,value=pulse(0),cycle=5),dict(address=0o177,value=pulse(0),cycle=15)]
  propagate_outputs(m,current,frames,0,20,1000)
  expected=1e-5*(1-math.exp(-.015/.1))+1e-5*(1-math.exp(-.005/.1))
  self.assertEqual(m.imu_fine_torquer.absolute_pulses,[2,0,0])
  self.assertAlmostEqual(m.stable[1],math.sin(expected/2),places=14)
  self.assertAlmostEqual(m.imu_fine_torquer.pending[0],2e-5-expected,places=14)
 def test_invalid_response_and_interval(self):
  for key,value in [('lag_s',0),('maximum_rate_rad_s',float('nan')),('provenance','')]:
   c=config();c['response'][key]=value
   with self.assertRaises(ValueError):ImuFineTorquer(c)
  t=ImuFineTorquer(config());before=t.snapshot()
  for dt in (True,0,-1,float('inf')):
   with self.assertRaises(ValueError):t.step([1,0,0,0],dt)
   self.assertEqual(t.snapshot(),before)
if __name__=='__main__':unittest.main()
