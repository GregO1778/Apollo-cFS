import copy,math,unittest
from cm_earth_landing import EarthLanding,configuration as landing_configuration
from escape_recovery import EscapeRecovery
from test_escape_tower_jettison import configuration as tower_configuration,advance
from test_escape_canard import air
from saturn_flight import SaturnFlight
from saturn_atmosphere import SaturnAtmosphere
from staging import ReleasedStage
from rigid_body import RigidBody

def recovery_configuration():
 landing=landing_configuration();landing.update(cover_mass_kg=.1,drogue_mass_kg=.1,cluster_efficiency=.001,suspension_lever_m=.001,available_mains=1)
 return dict(landing=landing,deployments={stage:dict(delay_s=delay,circuits={str(i):dict(powered=True,failed=False,delay_s=.03) for i in (1,2)},response=dict(threshold=.5,discharge_tau_s=.02,provenance='Estimated redundant recovery power')) for stage,delay in (('cover',.1),('drogue',.3),('main',.8))},provenance='Small interface fixture timing from actual tower release, not historical abort timing')

def configuration():
 c=tower_configuration();c['atmosphere']=air();c['escape']['recovery']=recovery_configuration();return c

class EscapeRecoveryTests(unittest.TestCase):
 def test_manual_deployments_order_arming_and_idempotence(self):
  e=EarthLanding(landing_configuration())
  with self.assertRaises(ValueError):e.command('main',1.)
  self.assertEqual(e.command('cover',1.),90.);self.assertEqual(e.command('cover',1.),0.);e.command('drogue',2.);self.assertEqual(e.command('main',3.),40.)
  e.advance(15.,0.,False);self.assertGreater(e.area,0.)
  with self.assertRaises(ValueError):e.command('main',1.)
  c=landing_configuration();c['armed']=False;e=EarthLanding(c);self.assertEqual(e.command('cover',1.),0.);self.assertEqual(e.events,[])
 def test_actual_escape_tower_and_recovery_continue_same_trajectory(self):
  p=SaturnFlight(configuration());advance(p,3.5);r=p.escape.recovery;b=next(b for b in p.bodies if b.name=='CM_ABORT')
  self.assertEqual([x['stage'] for x in r.releases],['cover','main']);self.assertAlmostEqual(b.mass,9.8);self.assertAlmostEqual(b.seconds,p.seconds)
  self.assertLess(p.escape.jettison.record['seconds'],r.landing.cover);self.assertLess(r.landing.cover,r.landing.drogue);self.assertLess(r.landing.drogue,r.landing.main)
  self.assertGreater(r.landing.area,0.);self.assertEqual(len(p.release_records),1)
  q=configuration();q['escape']['recovery']['landing']['armed']=False;z=SaturnFlight(q);advance(z,3.5);other=next(b for b in z.bodies if b.name=='CM_ABORT');self.assertNotEqual(b.velocity,other.velocity);self.assertEqual(other.mass,10.)
 def test_backup_failure_and_restored_supply_preserve_order(self):
  c=configuration()
  for stage in c['escape']['recovery']['deployments'].values():stage['circuits']['1']['powered']=False
  p=SaturnFlight(c);advance(p,2.5);self.assertIsNotNone(p.escape.recovery.landing.main)
  c['escape']['recovery']['deployments']['cover']['circuits']['2']['powered']=False;p=SaturnFlight(c);advance(p,2.5);r=p.escape.recovery;self.assertIsNone(r.landing.cover);self.assertIsNone(r.landing.drogue);self.assertIsNone(r.landing.main)
  p.set_abort_recovery_power('cover',2,True);advance(p,2.52);self.assertIsNone(p.escape.recovery.landing.cover);advance(p,2.56);self.assertIsNotNone(p.escape.recovery.landing.main)
 def test_terminal_surface_contact_records_same_preimpact_state(self):
  c=recovery_configuration();r=EscapeRecovery(c);body=ReleasedStage('CM_ABORT',10.,[1e6+1.,0.,0.],[-2.,0.,0.],0.,1e10,1e6,RigidBody([[10.,0.,0.],[0.,20.,0.],[0.,0.,20.]],[1.,0.,0.,0.],[0.,0.,0.]));a=SaturnAtmosphere(air())
  for _ in range(100):
   if body.impact:break
   r.step_body(body,.02,a,0.)
  self.assertIsNotNone(body.impact);self.assertEqual(r.landing.impact['seconds'],body.seconds);self.assertEqual(r.landing.impact['velocity_inertial_m_s'],body.velocity)
  before=body.snapshot();r.step_body(body,.02,a,0.);self.assertEqual(before,body.snapshot())
 def test_mass_release_ledger_conserves_linear_momentum(self):
  c=recovery_configuration();r=EscapeRecovery(c);body=ReleasedStage('CM_ABORT',10.,[2e6,0.,0.],[0.,3.,0.],.2,1e10,1e6,RigidBody([[10.,0.,0.],[0.,20.,0.],[0.,0.,20.]],[1.,0.,0.,0.],[.1,0.,0.]));a=SaturnAtmosphere(air())
  r.step_body(body,.02,a,0.);before=body.velocity[:];r.step_body(body,.02,a,0.);r.step_body(body,.02,a,0.)
  self.assertEqual(len(r.releases),1);ledger=r.releases[0];self.assertAlmostEqual(ledger['mass_kg'],.1);self.assertEqual(ledger['linear_momentum_kg_m_s'],[.1*x for x in ledger['velocity_m_s']]);self.assertAlmostEqual(ledger['angular_momentum_body_kg_m2_s'][0],.01)
 def test_invalid_configuration_and_missing_dependencies(self):
  c=configuration();del c['atmosphere']
  with self.assertRaises(ValueError):SaturnFlight(c)
  c=configuration();del c['escape']['tower_jettison']
  with self.assertRaises(ValueError):SaturnFlight(c)
  c=recovery_configuration();c['deployments']['main']['delay_s']=.1
  with self.assertRaises(ValueError):EscapeRecovery(c)
if __name__=='__main__':unittest.main()

