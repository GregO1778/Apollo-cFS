import math,unittest
from lm_dap_acceptance import control_error
from reference_frames import advance

class DapControlAxisTests(unittest.TestCase):
 def test_identity_and_roll_error(self):
  self.assertEqual(control_error([1,0,0,0],[0,0,0],[-.7,.8]),[0,0,0])
  result=control_error([1,0,0,0],[.3,0,0],[-.7,.8])
  self.assertAlmostEqual(result[0],.3);self.assertEqual(result[1:],[0,0])
 def test_nonorthogonal_qr_transformation(self):
  q=control_error([1,0,0,0],[0,.4,0],[-.6,.8])
  r=control_error([1,0,0,0],[0,0,.4],[-.6,.8])
  self.assertAlmostEqual(q[1],-.24);self.assertAlmostEqual(q[2],.24)
  self.assertAlmostEqual(r[1],.32);self.assertAlmostEqual(r[2],.32)
 def test_target_attained_and_quaternion_sign_invariance(self):
  attitude=advance([1,0,0,0],[0,math.radians(10),0],1)
  for q in (attitude,[-x for x in attitude]):
   for error in control_error(q,[0,10,0],[-.7,.8]):self.assertAlmostEqual(error,0)
if __name__=='__main__':unittest.main()
