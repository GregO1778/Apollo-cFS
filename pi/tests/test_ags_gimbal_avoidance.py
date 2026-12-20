import math,unittest
from ags_gimbal_avoidance import maneuver
from ags_atca import estimate
from lunar_environment import LunarEnvironment
from lm_control_data import rcs_configuration
from reference_frames import advance,multiply,gimbal_angles
from test_rcs_actuators import vehicle,lm

class GimbalAvoidanceTests(unittest.TestCase):
 def test_physical_jets_reduce_both_signs_with_rotated_outer_axes(self):
  for sign in (-1,1):
   for outer in (-1.,0.,1.):
    with self.subTest(sign=sign,outer=outer):
     c=vehicle();c['rcs']=rcs_configuration([6.3,0,0]);c['ags_atca']=estimate()
     c['rigid_body']['inertia_kg_m2']=[[5000,0,0],[0,5000,0],[0,0,5000]]
     p=LunarEnvironment(c);p.attitude=multiply(advance([1.,0,0,0],[0,0,1],sign*.85),advance([1.,0,0,0],[1,0,0],outer))
     s=lm(channel30=0o1000,input31=0o37777,ags_ports=[0]*17,channel32=0o77777)
     class Session:
      def command(self,computer,kind,address,value):s['input31']=value
      def advance(self,dt):p.step(dt,0o777777,s)
     fuel=p.rcs.fuel;stable=p.stable[:];r=maneuver(p,Session(),lambda _:s)
     self.assertIsNotNone(r);self.assertLessEqual(abs(gimbal_angles(p.attitude,p.stable)[2]),.62)
     self.assertLess(p.rcs.fuel,fuel);self.assertEqual(p.stable,stable);self.assertLess(max(map(abs,p.rate)),.003)
     self.assertEqual(s['input31'],0o37777);self.assertLessEqual(r['seconds'],15.)
 def test_safe_orientation_does_not_command_or_advance(self):
  p=LunarEnvironment(vehicle());self.assertIsNone(maneuver(p,None,None))
