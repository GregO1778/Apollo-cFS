import math,unittest
from sivb_passivation import SivbPassivation,COMMANDS
from saturn_propulsion import SaturnPropulsion,bench_configuration

def config():return dict(helium_kg=.1,helium_flow_kg_s=.01,fuel_flow_kg_s=.2,oxidizer_flow_kg_s=.4,fuel_exhaust_m_s=50.,oxidizer_exhaust_m_s=30.,valve_tau_s=.1,maximum_engine_fraction=.01,powered=True,failed_contacts=[],stuck_open=False,location_body_m=[0.,1.,0.],direction_body=[1.,0.,0.],provenance='Synthetic finite discharge and mount; no flight calibration')
def arm(p):
 for a in (0o57,0o3,0o25):p.command(a,p.seconds)
class PassivationTests(unittest.TestCase):
 def test_analytic_opening_and_refinement(self):
  for dt in (.02,.01,.005):
   p=SivbPassivation(config());arm(p)
   for i in range(round(1/dt)):p.advance((i+1)*dt,10.,10.,0.)
   area=1-.1*(1-math.exp(-10))
   self.assertAlmostEqual(p.fuel_vented,.2*area,places=12)
   self.assertAlmostEqual(p.impulse,(.2*50+.4*30)*area,places=12)
   self.assertAlmostEqual(p.helium+p.helium_vented,.1,places=12)
 def test_gas_exhaustion_splits_open_and_closing(self):
  c=config();c['helium_kg']=.00015;p=SivbPassivation(c);arm(p);p.advance(.02,10.,10.,0.)
  self.assertEqual(p.helium,0.)
  self.assertAlmostEqual(p.position,(1-math.exp(-.15))*math.exp(-.05),places=13)
  old=p.position;p.advance(.04,10.,10.,0.);self.assertLess(p.position,old)
 def test_engine_interlock_and_contact_faults(self):
  for failed in ('enabled','mainstage_open','helium_open'):
   c=config();c['failed_contacts']=[failed];p=SivbPassivation(c);arm(p);p.advance(.02,10.,10.,0.);self.assertEqual(p.impulse,0.)
  p=SivbPassivation(config());arm(p);p.advance(.02,10.,10.,.5);self.assertEqual(p.impulse,0.);self.assertFalse(p.start_allowed)
 def test_supply_loss_closes_and_lost_commands_not_replayed(self):
  p=SivbPassivation(config());p.config['powered']=False;arm(p);p.config['powered']=True
  self.assertFalse(any(p.contacts.values()));arm(p);p.advance(.02,10.,10.,0.);old=p.position
  p.config['powered']=False;p.advance(.04,10.,10.,0.);self.assertLess(p.position,old);self.assertGreater(p.impulse,0.)
 def test_stuck_open_finite_inventory_without_authorization(self):
  c=config();c['stuck_open']=True;p=SivbPassivation(c);r=p.advance(.02,.001,.002,0.)
  self.assertEqual(r['fuel_kg'],.001);self.assertEqual(r['oxidizer_kg'],.002);self.assertAlmostEqual(r['impulse_ns'],.11);self.assertFalse(p.start_allowed)
 def test_actual_plant_mass_impulse_and_selector_delivery(self):
  c=bench_configuration();c['stages']['SIVB']['passivation']=config();p=SaturnPropulsion(c)
  for seq,a in enumerate((0o57,0o3,0o25),1):
   cycle=seq-1;p.advance(cycle*168/2048000);p.consume(dict(sequence=seq,cycle=cycle,stage_mask=0o10000000,address=a))
  for i in range(50):p.advance((i+1)*.02)
  q=p.stages['SIVB']['passivation'];self.assertGreater(q.impulse,0.)
  self.assertAlmostEqual(p.mass+p.released_mass+p.external_consumed_mass+sum(s['burned'] for s in p.stages.values()),p.initial_mass,places=8)
  self.assertAlmostEqual(p.snapshot()['impulse_ns'],q.impulse)
  with self.assertRaisesRegex(ValueError,'passivation'):p._start('SIVB')
 def test_coupled_discharge_changes_translation_and_rotation(self):
  from saturn_flight import SaturnFlight
  from saturn_flight_fixture import configuration
  c=configuration();c['propulsion']['stages']['SIVB']['passivation']=config()
  p=SaturnFlight(c);baseline=SaturnFlight(configuration())
  arm(p.propulsion.stages['SIVB']['passivation'])
  for i in range(50):p.advance((i+1)*.02);baseline.advance((i+1)*.02)
  self.assertGreater(p.velocity[0],baseline.velocity[0])
  self.assertLess(p.body.rate[2],baseline.body.rate[2])
  self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass,places=10)
  self.assertIsNone(p.fault)
 def test_invalid_input_atomic_and_all_command_identities(self):
  p=SivbPassivation(config());before=p.snapshot()
  for t in (True,-1,.03,float('nan')):
   with self.assertRaises(ValueError):p.advance(t,1.,1.,0.)
   self.assertEqual(p.snapshot(),before)
  for a,(name,value) in COMMANDS.items():self.assertTrue(p.command(a,0));self.assertEqual(p.contacts[name],value)
  self.assertFalse(p.command(0o1,0))
if __name__=='__main__':unittest.main()

