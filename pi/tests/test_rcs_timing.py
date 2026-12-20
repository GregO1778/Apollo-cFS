import copy, unittest
from lm_control_data import timed_rcs_configuration
from rcs_actuators import RcsActuators

class TimedRcsTests(unittest.TestCase):
 def make(self):
  c=timed_rcs_configuration([0,0,0]);c['jets']=c['jets'][:1]
  return RcsActuators(c)
 def test_fractional_delayed_edge_near_boundary_at_long_elapsed_time(self):
  a=self.make();a.seconds=1000.;a.pending=[(1000.02-1e-10,0,True)]
  result=a.step(.02,0,0,True,0o77777)
  self.assertEqual(a.firings,1)
  self.assertGreater(result['burned_kg'],.0009525)
  self.assertLess(result['burned_kg'],.000952501)
 def test_minimum_pulse_integral_and_start_penalty(self):
  a=self.make();impulse=0
  for dt,word in ((.013,1),(.006,0),(.009,0),(.02,0)):
   impulse+=a.step(dt,word,0,True,0o77777)['force_body_n'][0]*dt
  self.assertAlmostEqual(impulse,-444.82*.009)
  self.assertAlmostEqual(a.burned,.161*.009+.0009525)
  self.assertEqual(a.firings,1)
 def test_interval_partition_invariance(self):
  def run(step):
   a=self.make();impulse=0
   for count,word in ((100,1),(100,0),(100,1),(100,0)):
    for _ in range(round(count*.001/step)):
     impulse+=a.step(step,word,0,True,0o77777)['force_body_n'][0]*step
   return impulse,a.burned,a.firings
  self.assertEqual(run(.005)[2],2)
  for actual,expected in zip(run(.005),run(.001)):self.assertAlmostEqual(actual,expected,places=10)
 def test_short_pulse_rejected_before_mutation(self):
  a=self.make();a.step(.01,1,0,True,0o77777);before=copy.deepcopy(a.__dict__)
  with self.assertRaisesRegex(ValueError,'shorter'):a.step(.01,0,0,True,0o77777)
  self.assertEqual(a.__dict__,before)
 def test_ownership_loss_cancels_pending_ignition(self):
  a=self.make();a.step(.01,1,0,True,0o77777)
  self.assertEqual(a.step(.02,1,0,False,0o77777)['force_body_n'],[0,0,0])
  self.assertEqual(a.firings,0);self.assertEqual(a.pending,[])
 def test_fuel_bounds_include_ignition_penalty(self):
  a=self.make();a.fuel=.0001;a.step(.02,1,0,True,0o77777)
  self.assertEqual(a.fuel,0);self.assertAlmostEqual(a.burned,.0001)
  self.assertEqual(a.last_force,[0,0,0])

class PlumeWrenchTests(unittest.TestCase):
 def test_attached_plume_force_and_datum_translation(self):
  from rigid_body import cross
  com=[4.7515,.0022,.0183]
  config=timed_rcs_configuration(com,True)
  config['jets']=[config['jets'][1]]
  a=RcsActuators(config)
  a.step(.02,2,0,True,0o77777)
  result=a.step(.02,2,0,True,0o77777)
  primary=[444.82,0,0];plume=[-35.586,-28.308,-28.308]
  expected_force=[x+y for x,y in zip(primary,plume)]
  lever=[6.31698-com[0],1.67894-com[1],1.67894-com[2]]
  datum=[6.4516-com[0],-com[1],-com[2]]
  expected_torque=[x+y+z for x,y,z in zip(cross(lever,primary),cross(datum,plume),[0,-111.663,111.663])]
  for x,y in zip(result['force_body_n'],expected_force):self.assertAlmostEqual(x,y)
  for x,y in zip(result['torque_body_nm'],expected_torque):self.assertAlmostEqual(x,y)
  displacement=[.1,-.02,.03];a.relocate(displacement)
  shifted=a.step(.02,2,0,True,0o77777)
  expected_shift=[x-y for x,y in zip(expected_torque,cross(displacement,expected_force))]
  for x,y in zip(shifted['torque_body_nm'],expected_shift):self.assertAlmostEqual(x,y)
 def test_separated_configuration_has_no_plume_wrench(self):
  config=timed_rcs_configuration([6,0,0],False)
  self.assertTrue(all('secondary_force_body_n' not in j for j in config['jets']))

if __name__=='__main__':unittest.main()
