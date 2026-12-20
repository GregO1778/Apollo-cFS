import copy,math,unittest
from saturn_escape import SaturnEscape
from saturn_escape_fixture import configuration
from staging import ReleasedStage
from rigid_body import RigidBody
class EscapeInstallationTests(unittest.TestCase):
 def body(self):return ReleasedStage('CM_ESCAPE',20.,[1000.,0.,0.],[0.,0.,0.],0.,1e-20,1.,RigidBody([[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],[1.,0.,0.,0.],[0.,0.,0.]))
 def model(self,direction,lever):
  c=configuration()['escape'];c['motor_installation']=dict(direction_body=direction,lever_body_m=lever,provenance='Independent vector/moment test');m=SaturnEscape(c);m.released=True;return m
 def test_canted_impulse_matches_independent_rocket_equation(self):
  unit=[math.cos(.2),0.,math.sin(.2)];m=self.model(unit,[0.,0.,0.]);b=self.body()
  for _ in range(50):m.step_body(b,.02)
  dv=100*math.log(20/19)
  self.assertLess(math.dist(b.velocity,[x*dv for x in unit]),1e-5);self.assertEqual(b.rigid.rate,[0.,0.,0.]);self.assertAlmostEqual(b.mass,19.)
 def test_lever_produces_independent_cross_product_moment(self):
  m=self.model([0.,1.,0.],[0.,0.,2.]);b=self.body();m.step_body(b,.02)
  self.assertAlmostEqual(b.rigid.rate[0],-8.,places=10);self.assertAlmostEqual(b.rigid.rate[1],0.);self.assertAlmostEqual(b.rigid.rate[2],0.)
 def test_legacy_axial_path_and_explicit_identity_are_identical(self):
  a=SaturnEscape(configuration()['escape']);a.released=True;b=self.model([1.,0.,0.],[0.,0.,0.]);x=self.body();y=self.body()
  for _ in range(30):a.step_body(x,.02);b.step_body(y,.02)
  self.assertEqual(x.snapshot(),y.snapshot());self.assertEqual(a.burned,b.burned)
 def test_failed_canted_motor_cannot_create_force_or_torque(self):
  m=self.model([0.,1.,0.],[0.,0.,2.]);m.config['motor_failed']=True;b=self.body();m.step_body(b,.02)
  self.assertEqual(b.rigid.rate,[0.,0.,0.]);self.assertLess(math.hypot(*b.velocity),1e-20);self.assertEqual(m.burned,0.);self.assertEqual(b.mass,20.)
 def test_invalid_installations_fail_before_release(self):
  good=dict(direction_body=[1.,0.,0.],lever_body_m=[0.,0.,0.],provenance='test')
  for key,value in [('direction_body',[2.,0.,0.]),('direction_body',[True,0.,0.]),('lever_body_m',[21.,0.,0.]),('lever_body_m',[float('nan'),0.,0.]),('provenance','')]:
   c=configuration()['escape'];c['motor_installation']=copy.deepcopy(good);c['motor_installation'][key]=value
   with self.assertRaises(ValueError):SaturnEscape(c)
if __name__=='__main__':unittest.main()
