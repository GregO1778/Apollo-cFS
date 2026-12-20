"""Power and numerical qualification for explicitly estimated alignment actuators."""
import copy,math,unittest
from imu_coarse_servo import ImuCoarseServo
from imu_fine_torquer import ImuFineTorquer
import test_guidance_power_coast as guidance_fixture

class HardwareQualification(unittest.TestCase):
 def servo(self):
  s=ImuCoarseServo(dict(rate_rad_s=.2,lag_s=.05,provenance='Engineering qualification fixture'))
  s.consume(0o12,0o50);return s
 def test_coarse_supply_loss_requires_fresh_enable_and_new_demand(self):
  s=self.servo();s.consume(0o174,100);q=s.step(.02,[1,0,0,0],[1,0,0,0]);pending=s.error[0]
  s.set_hardware(powered=False);self.assertEqual(s.error,[0,0,0]);self.assertEqual(s.discarded[0],pending)
  s.consume(0o12,0o50);s.consume(0o174,100);self.assertEqual(s.step(.2,[1,0,0,0],q),q)
  s.set_hardware(powered=True);s.consume(0o174,100);self.assertEqual(s.error,[0,0,0]);self.assertEqual(s.channel12,0)
  s.consume(0o12,0o50);self.assertEqual(s.step(.2,[1,0,0,0],q),q)
  s.consume(0o174,1);self.assertNotEqual(s.step(.02,[1,0,0,0],q),q)
 def test_coarse_failed_axis_cannot_replay_after_repair(self):
  s=self.servo()
  for axis in range(3):s.consume(0o174+axis,10)
  s.set_hardware(failed_axes=[1]);self.assertEqual(s.error[1],0);self.assertGreater(s.error[0],0);self.assertGreater(s.error[2],0)
  s.consume(0o175,12);self.assertEqual(s.rejected,[0,12,0]);s.set_hardware(failed_axes=[]);self.assertEqual(s.error[1],0)
  before=copy.deepcopy(s.__dict__)
  for bad in ([True],[3],[1,1],None):
   with self.assertRaises(ValueError):s.set_hardware(powered=1,failed_axes=bad)
   self.assertEqual(s.__dict__,before)
 def test_physical_guidance_outage_controls_coarse_supply(self):
  m=guidance_fixture.GuidanceCoastTests().model();m.imu_coarse_servo=self.servo();m.imu_coarse_servo.consume(0o174,100)
  m.isolate_guidance_power();self.assertFalse(m.imu_coarse_servo.powered);self.assertEqual(m.imu_coarse_servo.error,[0,0,0])
  q=m.stable[:];m.coast_without_guidance(.02);self.assertEqual(m.stable,q)
  m.energize_quarantined_supply();self.assertTrue(m.imu_coarse_servo.powered);self.assertEqual(m.imu_coarse_servo.channel12,0)
  self.assertFalse(m.guidance_quarantine['navigation_valid']);m.declare_guidance_core_loss(('LM',));self.assertFalse(m.imu_coarse_servo.powered)
 def test_coarse_and_fine_parameter_grid_against_integrated_ode(self):
  # Independent explicit midpoint integration of de/dt=-min(rate,e/tau).
  # Grid bounds are a declared engineering stress envelope, not measured hardware.
  for tau in (.01,.1,1.):
   for rate in (.0001,.01,1.):
    for sign in (-1,1):
     with self.subTest(lag=tau,rate=rate,sign=sign):
      quantum=2*math.pi/2**21;count=50;demand=count*quantum
      t=.2*tau+demand/rate;steps=10000;h=t/steps;e=demand
      for _ in range(steps):
       k=min(rate,max(0,e)/tau);mid=max(0,e-h*k/2);e=max(0,e-h*min(rate,mid/tau))
      fine=ImuFineTorquer(dict(radians_per_pulse=[quantum]*3,provenance='Nominal digital pulse scale',response=dict(lag_s=tau,maximum_rate_rad_s=rate,provenance='Engineering stress grid')))
      q=[1,0,0,0]
      for _ in range(count):fine.apply(q,0o14001|(0o40000 if sign<0 else 0))
      result=fine.step(q,t);angle=sign*(demand-e)
      self.assertAlmostEqual(result[1],math.sin(angle/2),delta=2e-10)
      self.assertLessEqual(abs(demand-abs(fine.pending[0])),rate*t+1e-14)
      # Coarse solver has a different pulse scale and gimbal-axis convention.
      coarse=ImuCoarseServo(dict(rate_rad_s=rate,lag_s=tau,provenance='Engineering stress grid'));coarse.consume(0o12,0o50);coarse.consume(0o174,1|(0o40000 if sign<0 else 0))
      demand=coarse.quantum;t=.2*tau+demand/rate;h=t/steps;e=demand
      for _ in range(steps):
       k=min(rate,max(0,e)/tau);mid=max(0,e-h*k/2);e=max(0,e-h*min(rate,mid/tau))
      result=coarse.step(t,q,q)
      self.assertAlmostEqual(result[1],-math.sin(sign*(demand-e)/2),delta=2e-9)
if __name__=='__main__':unittest.main()
