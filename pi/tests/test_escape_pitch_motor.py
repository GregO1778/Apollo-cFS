import math,unittest
from escape_pitch_motor import EscapePitchMotor,source_estimate
from saturn_escape import SaturnEscape
from saturn_escape_fixture import configuration
from saturn_flight import SaturnFlight
from staging import ReleasedStage
from rigid_body import RigidBody

class EscapePitchTests(unittest.TestCase):
 def motor(self):return dict(armed=True,failed=False,fuel_kg=.1,impulse_n_s=10.,duration_s=.1,direction_body=[0.,1.,0.],lever_body_m=[2.,0.,0.],provenance='Small finite analytical test')
 def test_source_totals_and_step_partition(self):
  cfg=source_estimate(armed=True,lever_body_m=[2.,0.,0.],direction_body=[0.,1.,0.])
  for dt in (.02,.01,.005):
   m=EscapePitchMotor(cfg)
   for _ in range(round(1/dt)):m.step(dt)
   self.assertAlmostEqual(m.impulse,1750*4.4482216152605,places=8);self.assertAlmostEqual(m.burned,8.9*.45359237,places=12)
   self.assertEqual(m.step(dt), (0.,[0.,0.,0.],[0.,0.,0.]))
 def test_failed_or_unarmed_never_spends_inventory(self):
  for key,val in (('armed',False),('failed',True)):
   c=self.motor();c[key]=val;m=EscapePitchMotor(c)
   for _ in range(10):self.assertEqual(m.step(.02),(0.,[0.,0.,0.],[0.,0.,0.]))
   self.assertEqual(m.burned,0.);self.assertEqual(m.impulse,0.)
 def test_transverse_impulse_and_torque_reach_released_body(self):
  c=configuration()['escape'];c['motor_failed']=True;c['pitch_motor']=self.motor();m=SaturnEscape(c);m.released=True
  b=ReleasedStage('CM_ESCAPE',20.,[1000.,0.,0.],[0.,0.,0.],0.,1e-20,1.,RigidBody([[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],[1.,0.,0.,0.],[0.,0.,0.]))
  for _ in range(5):m.step_body(b,.02)
  self.assertAlmostEqual(b.mass,19.9);self.assertGreater(b.velocity[1],.1);self.assertGreater(b.rigid.rate[2],1.);self.assertAlmostEqual(m.pitch.impulse,10.)
  self.assertEqual(m.burned,0.);self.assertEqual(m.impulse,0.)
 def test_actual_eds_release_and_combined_inventory(self):
  c=configuration();c['escape']['pitch_motor']=self.motor();p=SaturnFlight(c);p.body.rate=[.5,0.,0.]
  for _ in range(40):p.advance(p.seconds+.02)
  self.assertTrue(p.escape.released);self.assertAlmostEqual(p.escape.pitch.burned,.1);self.assertAlmostEqual(p.escape.burned,1.);self.assertAlmostEqual(p.bodies[0].mass,18.9)
  self.assertEqual(len(p.release_records),1)
 def test_geometry_and_payload_inventory_fail_closed(self):
  c=self.motor();c['direction_body']=[0.,2.,0.]
  with self.assertRaises(ValueError):EscapePitchMotor(c)
  c=configuration();c['escape']['pitch_motor']=self.motor();c['escape']['pitch_motor']['fuel_kg']=10.
  with self.assertRaises(ValueError):SaturnFlight(c)

if __name__=='__main__':unittest.main()
