import copy,math,unittest
from sivb_repressurization import SivbRepressurization,COMMANDS
from sivb_tank_vents import SivbTankVents
from sivb_lox_pressure import SivbLoxPressure,estimate
from test_sivb_tank_vents import config as vents
from saturn_propulsion import SaturnPropulsion,bench_configuration

def config():return dict(ambient_gas_kg=2.,cryo_gas_kg=2.,gas_constant_j_kg_k=2077.,ambient_temperature_k=300.,cold_temperature_k=30.,initial_temperature_k=30.,heat_capacity_j_k=10000.,heat_loss_w_k=500.,fuel_flow_kg_s=.02,mixture_ratio=6.,fuel_heat_j_kg=1e8,heat_efficiency=.1,maximum_temperature_k=1000.,valve_tau_s=.02,gas_flow_kg_s=1.,lh2_target_pa=300000.,lox_target_pa=300000.,powered=True,failed_contacts=[],initial_ambient_mode=True,initial_ambient_closed=True,provenance='Synthetic finite-source and heat-exchanger values; no historical calibration')

def shared():return SivbTankVents(vents()),SivbLoxPressure(estimate(200.))
def step(p,h,l,t,fuel=100.,ox=200.):
 l.advance(t,ox);r=p.advance(t,fuel,ox,h,l);h.advance(t,fuel-r['fuel_kg'],l);return r

class RepressTests(unittest.TestCase):
 def test_ambient_inhibit_release_is_not_itself_flow_command(self):
  p=SivbRepressurization(config());h,l=shared();initial=(h.gas,l.tank)
  p.command(0o101,0);step(p,h,l,.02);self.assertEqual((h.gas,l.tank),initial)
  p.command(0o17,.02);p.command(0o142,.02);step(p,h,l,.04)
  self.assertGreater(h.gas,initial[0]);self.assertGreater(l.tank,initial[1]);self.assertEqual(p.bottles['cryo'],2.)
  self.assertAlmostEqual(sum(p.bottles.values())+p.transferred,4.,places=12)
 def test_finite_source_shared_proportionally_and_no_mass_created(self):
  c=config();c['ambient_gas_kg']=.001;p=SivbRepressurization(c);h,l=shared();initial=h.gas+l.tank
  for a in (0o101,0o17,0o142):p.command(a,0)
  step(p,h,l,.02);self.assertEqual(p.bottles['ambient'],0.);self.assertAlmostEqual(h.gas+l.tank-initial,.001,places=12)
  self.assertGreater(h.gas,2.);self.assertAlmostEqual(p.transferred,.001)
 def test_burner_ignition_hold_shutdown_and_finite_propellant(self):
  p=SivbRepressurization(config());h,l=shared()
  for a in (0o175,0o107):p.command(a,0)
  step(p,h,l,.02);self.assertFalse(p.flame);self.assertEqual(p.burned,0.)
  p.command(0o154,.02);r=step(p,h,l,.04);self.assertTrue(p.flame);self.assertGreater(r['fuel_kg'],0.)
  p.command(0o27,.04);p.command(0o173,.04);p.command(0o47,.04)
  r=step(p,h,l,.06,fuel=99.,ox=199.);self.assertTrue(p.flame);self.assertGreater(p.temperature,30.)
  p.command(0o133,.06);p.command(0o4,.06)
  ox=198.
  for i in range(1,31):
   r=step(p,h,l,.06+i*.02,fuel=h.fuel,ox=ox);ox-=r['oxidizer_kg']
  self.assertFalse(p.flame)
 def test_auto_cutoff_never_ignites_and_requires_explicit_disarm(self):
  c=config();c.update(lh2_target_pa=100000.,lox_target_pa=100000.);p=SivbRepressurization(c);h,l=shared()
  for a in (0o175,0o107,0o154,0o147):p.command(a,0)
  step(p,h,l,.02);self.assertTrue(p.tripped);self.assertFalse(p.flame);self.assertEqual(p.burned,0.)
  p.command(0o127,.02);self.assertFalse(p.tripped);self.assertFalse(p.flame)
  step(p,h,l,.04);self.assertFalse(p.flame);self.assertEqual(p.targets,dict(fuel=0.,lox=0.))
 def test_failed_contact_and_power_recovery_no_uncommanded_restart(self):
  c=config();c['failed_contacts']=['exciter'];p=SivbRepressurization(c);h,l=shared()
  for a in (0o175,0o107,0o154):p.command(a,0)
  step(p,h,l,.02);self.assertFalse(p.flame)
  c=config();c['powered']=False;p=SivbRepressurization(c);h,l=shared()
  for a in (0o175,0o107,0o154):p.command(a,0)
  p.config['powered']=True;step(p,h,l,.02);self.assertFalse(p.flame)
 def test_thermal_failure_does_not_commit_any_shared_inventory(self):
  c=config();c['maximum_temperature_k']=30.;p=SivbRepressurization(c);h,l=shared()
  for a in (0o175,0o107,0o154):p.command(a,0)
  l.advance(.02,200.);before=(p.snapshot(),h.snapshot(),l.snapshot())
  with self.assertRaisesRegex(ValueError,'heat-exchanger'):p.advance(.02,100.,200.,h,l)
  self.assertEqual((p.snapshot(),h.snapshot(),l.snapshot()),before)
 def test_actual_plant_consumes_burner_propellant_and_conserves_total_mass(self):
  c=bench_configuration();s=c['stages']['SIVB'];s['lox_pressure']=estimate(s['oxidizer_kg']);s['tank_vents']=vents(s['fuel_kg']);s['repressurization']=config();p=SaturnPropulsion(c)
  for a in (0o175,0o107,0o154,0o101,0o17,0o142):p._command('SIVB',a)
  for i in range(30):p.advance((i+1)*.02)
  s=p.stages['SIVB'];self.assertGreater(s['repressurization'].burned,0.);self.assertLess(s['fuel'],c['stages']['SIVB']['fuel_kg']);self.assertGreater(s['tank_vents'].pressure,247440.)
  self.assertAlmostEqual(p.mass+p.released_mass+p.external_consumed_mass+sum(x['burned'] for x in p.stages.values()),p.initial_mass,places=8)
 def test_cold_mode_uses_separate_source_and_heated_lox_regulator_does_not_overfill(self):
  p=SivbRepressurization(config());h,l=shared()
  for a in (0o1,0o17,0o142):p.command(a,0)
  step(p,h,l,.02);self.assertEqual(p.bottles['ambient'],2.);self.assertLess(p.bottles['cryo'],2.)
  # Existing flight pressurization must use current tank temperature after
  # another physical source changes it, not its initial configuration value.
  l=SivbLoxPressure(estimate(200.));l.temperature=400.;before=l.tank
  l.command(0o172,0);l.command(0o171,0);l.advance(.02,200.)
  self.assertEqual(l.tank,before)
 def test_actual_power_outage_extinguishes_and_requires_fresh_exciter(self):
  p=SivbRepressurization(config());h,l=shared()
  for a in (0o175,0o107,0o154):p.command(a,0)
  r=step(p,h,l,.02);self.assertTrue(p.flame);ox=200.-r['oxidizer_kg']
  p.config['powered']=False;r=step(p,h,l,.04,fuel=h.fuel,ox=ox);self.assertFalse(p.flame)
  p.config['powered']=True;r=step(p,h,l,.06,fuel=h.fuel,ox=ox);self.assertFalse(p.flame)
  p.command(0o154,.06);r=step(p,h,l,.08,fuel=h.fuel,ox=ox);self.assertTrue(p.flame)
 def test_propellant_exhaustion_caps_burn_and_preserves_ratio(self):
  p=SivbRepressurization(config());h,l=shared()
  for a in (0o175,0o107,0o154):p.command(a,0)
  l.advance(.02,1e-7);r=p.advance(.02,1e-7,1e-7,h,l)
  self.assertLessEqual(r['fuel_kg'],1e-7);self.assertLessEqual(r['oxidizer_kg'],1e-7)
  self.assertAlmostEqual(r['fuel_kg']*6,r['oxidizer_kg'],places=20)
 def test_all_source_contacts_have_configured_consumer(self):
  for a in COMMANDS:
   c=bench_configuration();s=c['stages']['SIVB'];s['lox_pressure']=estimate(s['oxidizer_kg']);s['tank_vents']=vents(s['fuel_kg']);s['repressurization']=config();p=SaturnPropulsion(c)
   p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=a));self.assertNotIn('SIVB/'+format(a,'03o'),p.unmodeled)
if __name__=='__main__':unittest.main()
