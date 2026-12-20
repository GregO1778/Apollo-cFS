import unittest,math
from csm_rcs_configuration import service_module_jets,QUAD_ROLL_RAD
from rcs_actuators import RcsActuators

class CsmRcsMapTests(unittest.TestCase):
 def wrench(self,a,b):
  p=RcsActuators(dict(fuel_kg=100,enabled=True,jets=service_module_jets(2,0,100,300,0,quad_roll_rad=0),provenance='Synthetic functional map'))
  return p.step(.02,a,b,True)
 def test_source_pitch_yaw_and_both_roll_selections(self):
  for channel,mask,axis in ((5,0o17,1),(5,0o360,2),(6,0o17,0),(6,0o360,0)):
   for word,sign in ((0o5125,1),(0o5252,-1)):
    r=self.wrench(word&mask if channel==5 else 0,word&mask if channel==6 else 0)
    self.assertEqual(r['force_body_n'],[0,0,0]);self.assertEqual(r['torque_body_nm'][axis],sign*400)
    self.assertTrue(all(v==0 for i,v in enumerate(r['torque_body_nm']) if i!=axis))
 def test_source_translation_words_have_no_rotation(self):
  for word,sign in ((0o231,1),(0o146,-1)):
   for channel,mask,axis in ((5,0o377,0),(6,0o360,1),(6,0o17,2)):
    r=self.wrench(word&mask if channel==5 else 0,word&mask if channel==6 else 0)
    self.assertEqual(r['torque_body_nm'],[0,0,0]);self.assertEqual(r['force_body_n'][axis],sign*(400 if axis==0 else 200))
 def test_all_sixteen_wires_have_unique_jet_and_balanced_full_firing(self):
  jets=service_module_jets(2,-1,100,300,.02);self.assertEqual(len({(j['channel'],j['bit']) for j in jets}),16)
  r=self.wrench(0o377,0o377);self.assertEqual(r['force_body_n'],[0,0,0]);self.assertEqual(r['torque_body_nm'],[0,0,0]);self.assertGreater(r['burned_kg'],0)
 def test_quad_offset_inverts_source_amgb_at_zero_gimbal_angles(self):
  p=RcsActuators(dict(fuel_kg=100,enabled=True,jets=service_module_jets(2,0,100,300,0),provenance='Source offset functional map'))
  r=p.step(.02,0o5,0,True);x,y,z=r['torque_body_nm'];a=-QUAD_ROLL_RAD
  self.assertAlmostEqual(x,0);self.assertAlmostEqual(math.cos(a)*y-math.sin(a)*z,400)
  self.assertAlmostEqual(math.sin(a)*y+math.cos(a)*z,0)
if __name__=='__main__':unittest.main()
