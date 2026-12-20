import copy,unittest
from types import SimpleNamespace
from escape_canard import EscapeCanard
from saturn_atmosphere import SaturnAtmosphere
from saturn_escape_fixture import configuration as escape_fixture
from saturn_flight import SaturnFlight

def configuration():
 return dict(delay_s=.04,circuits={str(i):dict(powered=True,failed=False,delay_s=.01) for i in (1,2)},response=dict(threshold=.5,discharge_tau_s=.02,provenance='Estimated independent deployment firing stores'),surfaces=[dict(drag_area_m2=1.,normal_body=[0.,1.,0.],lever_body_m=[2.,0.,0.])],provenance='Analytical flat-plate deployment bench, not Apollo calibration')
def air():
 return dict(radius_m=1e6,angular_velocity_inertial_rad_s=[0.,0.,0.],profile=[dict(altitude_m=h,density_kg_m3=.1,wind_inertial_m_s=[0.,0.,0.]) for h in (0.,2e6)],stages={s:dict(drag_area_m2=0.,center_body_m=[0.,0.,0.]) for s in ('SIC','SII','SIVB')},provenance='Synthetic constant-density atmosphere')
def body():return SimpleNamespace(name='CM_ESCAPE',seconds=0.,position=[2e6,0.,0.],velocity=[0.,10.,0.],rigid=SimpleNamespace(attitude=[1.,0.,0.,0.],rate=[0.,0.,0.]))
class CanardTests(unittest.TestCase):
 def test_exact_firing_boundary_and_analytical_force_torque(self):
  m=EscapeCanard(configuration());b=body();a=SaturnAtmosphere(air())
  for t in (0.,.02):
   b.seconds=t;self.assertEqual(m.wrench(b,.02,0.,a),([0.,0.,0.],[0.,0.,0.]))
  b.seconds=.04;f,t=m.wrench(b,.02,0.,a)
  self.assertAlmostEqual(f[1],-2.5);self.assertAlmostEqual(t[2],-5.)
  b.seconds=.06;f,t=m.wrench(b,.02,0.,a);self.assertAlmostEqual(f[1],-5.);self.assertAlmostEqual(t[2],-10.)
  self.assertAlmostEqual(m.deployed_at,.05);self.assertEqual(len(m.events),1)
 def test_power_loss_backup_and_recovery(self):
  for backup in (True,False):
   c=configuration();c['circuits']['1']['powered']=False;c['circuits']['2']['powered']=backup;m=EscapeCanard(c);b=body();a=SaturnAtmosphere(air())
   for n in range(4):b.seconds=n*.02;m.wrench(b,.02,0.,a)
   self.assertEqual(m.deployed_at is not None,backup)
   if not backup:
    m.set_power(2,True,.08);b.seconds=.08;m.wrench(b,.02,0.,a);self.assertAlmostEqual(m.deployed_at,.09)
 def test_wind_relative_velocity_and_rotation_at_surface(self):
  c=configuration();c['delay_s']=0.;m=EscapeCanard(c);b=body();cfg=air()
  for row in cfg['profile']:row['wind_inertial_m_s']=[0.,10.,0.]
  b.seconds=.1;self.assertEqual(m.wrench(b,.02,0.,SaturnAtmosphere(cfg)),([0.,0.,0.],[0.,0.,0.]))
  b.seconds=.12;b.rigid.rate=[0.,0.,1.];f,t=m.wrench(b,.02,0.,SaturnAtmosphere(cfg));self.assertAlmostEqual(f[1],-.2);self.assertAlmostEqual(t[2],-.4)
 def test_actual_escape_canard_changes_released_body_without_mass_creation(self):
  c=escape_fixture();c['escape']['canard']=configuration();c['escape']['canard']['surfaces'][0]['drag_area_m2']=.01;c['atmosphere']=air();c['body_rate_rad_s']=[.5,0.,0.];p=SaturnFlight(c)
  q=copy.deepcopy(c)
  for channel in q['escape']['canard']['circuits'].values():channel['powered']=False
  z=SaturnFlight(q)
  for n in range(30):p.advance((n+1)*.02);z.advance((n+1)*.02)
  self.assertIsNotNone(p.escape.canard.deployed_at);self.assertIsNone(z.escape.canard.deployed_at)
  self.assertEqual(p.bodies[0].mass,z.bodies[0].mass);self.assertNotEqual(p.bodies[0].velocity,z.bodies[0].velocity)
  self.assertLess(p.bodies[0].rigid.rate[2],z.bodies[0].rigid.rate[2])
 def test_missing_atmosphere_and_invalid_surface_rejected(self):
  c=escape_fixture();c['escape']['canard']=configuration()
  with self.assertRaises(ValueError):SaturnFlight(c)
  c=configuration();c['surfaces'][0]['normal_body']=[0.,2.,0.]
  with self.assertRaises(ValueError):EscapeCanard(c)
if __name__=='__main__':unittest.main()
