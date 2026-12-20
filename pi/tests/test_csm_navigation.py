import copy,math,unittest
from csm_navigation import CsmNavigation
from csm_rcs_vehicle import CsmRcsVehicle
from gravity_field import GravityField
from test_csm_rcs_vehicle import configuration as vehicle_configuration,word

def configuration():
 return dict(stable_to_inertial=[1,0,0,0],imu_to_body=[1,0,0,0],location_body_m=[0,0,0],calibration={},fine_torquer=dict(radians_per_pulse=[1e-5]*3,provenance='Synthetic torquer'),provenance='Synthetic navigation fixture')

class CsmNavigationTests(unittest.TestCase):
 def test_cm_feedback_reaches_original_warning_and_recovery_region(self):
  from reference_frames import gimbal_angles
  for degrees in (65.,75.,86.):
   angle=math.radians(degrees);q=[math.cos(angle/2),0,0,math.sin(angle/2)]
   n=CsmNavigation(configuration())
   with self.assertRaises(ValueError):gimbal_angles(q,[1,0,0,0])
   result=n.cdu_pulses(q,2.)
   self.assertLessEqual(abs(result[2]-degrees/360*32768),1.)
  q=[math.cos(math.radians(89.5)/2),0,0,math.sin(math.radians(89.5)/2)]
  with self.assertRaises(ValueError):n.cdu_pulses(q,2.)
 def test_pipa_quantization_matches_rocket_equation_and_gravity_is_excluded(self):
  c=vehicle_configuration();c['navigation']=configuration();p=CsmRcsVehicle(c)
  for _ in range(50):p.step(.02)
  self.assertEqual(p.navigation.pipa,[0,0,0])
  p.consume(word(1,1000,1),1000)
  for _ in range(50):p.step(.02)
  dv=300*9.80665*math.log(110/(110-p.rcs.burned))
  self.assertEqual(p.navigation.pipa[0],int(dv/.0585))
  self.assertAlmostEqual(float(p.navigation.remainders[0])*.0585+p.navigation.pipa[0]*.0585,dv,delta=1e-9)
  a=p.navigation.feedback(p.body.attitude,1);self.assertEqual(a['pipa'],p.navigation.pipa)
  self.assertEqual(p.navigation.feedback(p.body.attitude,.02)['pipa'],[0,0,0])
 def test_rigid_sensor_offset_includes_rotation_and_differential_gravity(self):
  c=configuration();c['location_body_m']=[2,0,0];n=CsmNavigation(c);g=GravityField(1e5,1)
  n.measure(.01,[100,0,0],[1,0,0,0],[0,0,1],[0,0,2],[3,0,0],g)
  # a_COM=3; centripetal=-2, Euler=+4 y; local gravity differs.
  self.assertAlmostEqual(n.last_force[0],1-10+1e5/102**2)
  self.assertAlmostEqual(n.last_force[1],4)
 def test_frame_mount_and_bias_are_applied(self):
  c=configuration();c['stable_to_inertial']=[math.sqrt(.5),0,0,math.sqrt(.5)];c['calibration']={'bias_m_s2':[.1,0,0]};n=CsmNavigation(c)
  n.measure(.02,[100,0,0],[1,0,0,0],[0,0,0],[0,0,0],[1,0,0],GravityField(1,1))
  self.assertAlmostEqual(n.last_force[0],.1);self.assertAlmostEqual(n.last_force[1],-1)
 def test_zero_reacquisition_and_rate_limit(self):
  n=CsmNavigation(configuration());q=[math.cos(.05),math.sin(.05),0,0]
  n.consume(0o12,0o20);self.assertEqual(n.cdu_pulses(q,.02),[0,0,0])
  n.consume(0o12,0);self.assertEqual(n.cdu_pulses(q,.02),[128,0,0])
  for _ in range(4):n.cdu_pulses(q,.02)
  self.assertEqual(n.cdu[0],int(.1/(2*math.pi/32768)))
 def test_coarse_alignment_rejected_and_vehicle_transaction_preserved(self):
  c=vehicle_configuration();c['navigation']=configuration();p=CsmRcsVehicle(c);before=p.navigation.snapshot()
  with self.assertRaisesRegex(ValueError,'coarse'):p.propagate([word(1,10,1,0o174)],20,1000)
  self.assertEqual(p.navigation.snapshot(),before);self.assertEqual(p.seconds,0)
 def test_configured_coarse_servo_moves_platform_and_measured_cdu(self):
  c=vehicle_configuration();c['navigation']=configuration();c['navigation']['coarse_servo']=dict(rate_rad_s=.2,lag_s=.05,provenance='Estimated fixture servo')
  p=CsmRcsVehicle(c);p.propagate([word(1,0,0o50,0o12),word(2,5,100,0o174)],20,1000)
  for _ in range(100):p.step(.02)
  self.assertEqual(p.body.attitude,[1,0,0,0]);self.assertEqual(p.navigation.pipa,[0,0,0])
  result=p.navigation.feedback(p.body.attitude,2)
  self.assertLessEqual(abs(result['cdu'][0]-400),1)
  self.assertEqual(result['cdu'][1:],[0,0]);self.assertTrue(p.navigation.snapshot()['coarse_alignment_modeled'])
 def test_transaction_copy_matches_full_copy_and_isolates_mutable_states(self):
  c=vehicle_configuration();c['navigation']=configuration();c['navigation']['coarse_servo']=dict(rate_rad_s=.2,lag_s=.05,provenance='Estimated fixture servo')
  p=CsmRcsVehicle(c);q=copy.deepcopy(p);q._transaction_copy=lambda:copy.deepcopy(q)
  for model in (p,q):
   model.consume(word(1,0,0o50,0o12),1000)
   model.consume(word(2,0,50,0o174),1000)
   model.consume(word(3,0,1),1000)
   for _ in range(5):model.step(.02)
  self.assertEqual(p.snapshot(),q.snapshot())
  clone=p._transaction_copy();clone.navigation.coarse.error[0]+=1;clone.rcs.jets[0]['level']=123;clone.navigation.cdu[0]=5
  self.assertNotEqual(clone.navigation.coarse.error,p.navigation.coarse.error)
  self.assertNotEqual(clone.rcs.jets[0]['level'],p.rcs.jets[0]['level']);self.assertEqual(p.navigation.cdu,[0,0,0])
if __name__=='__main__':unittest.main()
