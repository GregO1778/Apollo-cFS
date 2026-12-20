import math, unittest
from descent_gimbal import DescentGimbal
from descent_acceptance import configuration
from lunar_environment import LunarEnvironment
from lm_control_data import verify_source, mass_properties, rcs_configuration
from rcs_actuators import RcsActuators
from rigid_body import tensor

class LmControlDataTests(unittest.TestCase):
 def test_source_and_mass_interpolation(self):
  self.assertEqual(len(verify_source()),64)
  for stage in ('descent','ascent'):
   for f in [i/100 for i in range(101)]:
    p=mass_properties(stage,f);tensor(p['inertia_kg_m2'])
    self.assertFalse(p['apollo17_calibrated'])
  self.assertEqual(mass_properties('descent',1)['mass_kg'],15025.3)
  self.assertEqual(mass_properties('ascent',0)['mass_kg'],2629.9)
  for f in (-.1,1.1,True,float('nan')):
   with self.assertRaises(ValueError):mass_properties('ascent',f)
 def test_jet_pair_produces_positive_outer_gimbal_torque(self):
  c=rcs_configuration([4.7515,.0022,.0183]);a=RcsActuators(c)
  self.assertEqual(len(a.jets),16)
  result=a.step(.01,0,0x50,True,0o77777)
  self.assertEqual(result['force_body_n'],[0,0,0])
  self.assertAlmostEqual(result['torque_body_nm'][0],2*444.82*1.5621)
 def test_original_lm_thrust_axis_is_supported(self):
  c=configuration();c['main_engine_direction_body']=[1,0,0]
  m=LunarEnvironment(c)
  state=dict(channel30=0,channel11=0o10000,throttle=dict(positive=0,negative=0,zero=0))
  m.step(.02,0o777777,state)
  self.assertGreater(m.velocity[0],0)
  self.assertEqual(m.velocity[1],0)
 def test_gimbal_axis_consistency_and_unit_validation(self):
  c=configuration(True)
  c['main_engine_direction_body']=[1,0,0]
  c['descent_gimbal'].update(nominal_direction_body=[1,0,0],pitch_axis_body=[0,1,0],roll_axis_body=[0,0,1])
  m=LunarEnvironment(c)
  d=m.descent_gimbal.direction([.01,0])
  self.assertAlmostEqual(d[0],math.cos(.01));self.assertAlmostEqual(d[2],-math.sin(.01))
  c['main_engine_direction_body']=[0,0,1]
  with self.assertRaisesRegex(ValueError,'axes must agree'):LunarEnvironment(c)
  c['main_engine_direction_body']=[0,0,2]
  with self.assertRaisesRegex(ValueError,'Unit main'):LunarEnvironment(c)

if __name__=='__main__':unittest.main()
