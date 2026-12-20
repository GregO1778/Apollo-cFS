import copy,math,unittest
from sivb_start_preparation import SivbStartPreparation,engineering_configuration,EXTRA_COMMANDS
from saturn_propulsion import SaturnPropulsion,bench_configuration

def config():
 c=engineering_configuration();c['physical_tank']=dict(capacity_kg=1.,vent_tau_s=.5,provenance='Synthetic effective H2 inventory; liquid conversion and balanced expulsion estimates');return c

class PhysicalStartTests(unittest.TestCase):
 def test_simultaneous_recharge_vent_analytic_and_refinement(self):
  for dt in (.02,.01,.005):
   c=config();c['initial_charge']=.4;p=SivbStartPreparation(c);p.command(0o15,0);p.command(0o177,0);fuel=10.
   for i in range(round(1/dt)):
    r=p.advance((i+1)*dt,.003,fuel);fuel-=r['fuel_to_gas_kg']
   eq=.2/2.2;expected=eq+(.4-eq)*math.exp(-2.2)
   self.assertAlmostEqual(p.charge,expected,places=12)
   self.assertAlmostEqual(p.charge+p.vented_kg+fuel,10.4,places=12)
 def test_source_depletion_splits_recharge_without_creating_mass(self):
  c=config();c['initial_charge']=.1;p=SivbStartPreparation(c);p.command(0o15,0);p.command(0o177,0)
  r=p.advance(.02,.003,1e-5)
  self.assertEqual(r['fuel_to_gas_kg'],1e-5);self.assertGreater(r['vented_kg'],0.)
  self.assertAlmostEqual(p.charge+r['vented_kg'],.10001,places=13)
 def test_second_burn_and_open_vent_interlocks(self):
  p=SivbStartPreparation(config());p.command(0o151,0);p.start();self.assertAlmostEqual(p.spent_kg,.8)
  p.charge=1.
  with self.assertRaisesRegex(ValueError,'second-burn'):p.start()
  p.command(0o103,0);p.command(0o177,0)
  with self.assertRaisesRegex(ValueError,'vent open'):p.start()
  p.command(0o137,0);p.start();self.assertEqual(p.starts,2)
  p.charge=1.;p.command(0o34,0)
  with self.assertRaisesRegex(ValueError,'second-burn'):p.start()
 def test_chilldown_shutoff_changes_actual_conditioning_and_recovers(self):
  c=config();c['warm_tau_s']=.1;c['chill_tau_s']=.1;p=SivbStartPreparation(c);p.command(0o125,0)
  for i in range(10):p.advance((i+1)*.02,.003,10.)
  self.assertAlmostEqual(p.chill[0],math.exp(-2));p.command(0o65,.2)
  for i in range(10):p.advance(.2+(i+1)*.02,.003,10.)
  self.assertGreater(min(p.chill),.8)
 def test_actual_plant_vent_start_and_recharge_conserve_mass(self):
  c=bench_configuration();c['start_preparation']=config();p=SaturnPropulsion(c);p.start_preparation.command(0o177,0)
  for i in range(10):p.advance((i+1)*.02,None,.003)
  self.assertGreater(p.external_consumed_mass,0.)
  p.start_preparation.command(0o137,.2);p.start_preparation.command(0o15,.2)
  fuel=p.stages['SIVB']['fuel']
  for i in range(100):p.advance(.2+(i+1)*.02,None,.003)
  self.assertLess(p.stages['SIVB']['fuel'],fuel)
  self.assertAlmostEqual(p.mass+p.released_mass+p.external_consumed_mass+sum(s['burned'] for s in p.stages.values()),p.initial_mass,places=8)
  self.assertIs(p.start_preparation,p.stages['SIVB']['start_preparation'])
  clone=copy.deepcopy(p);self.assertIs(clone.start_preparation,clone.stages['SIVB']['start_preparation'])
 def test_actual_parent_start_spends_gas_once_and_conserves_mass(self):
  c=bench_configuration();c['start_preparation']=config();p=SaturnPropulsion(c)
  p.stages['SIC']['attached']=False;p.stages['SII']['attached']=False;p.interstage_released=True;p.released_mass=p.initial_mass-p.mass
  p.start_preparation.command(0o151,0);before=p.mass;p._start('SIVB')
  self.assertAlmostEqual(before-p.mass,.8);self.assertAlmostEqual(p.external_consumed_mass,.8)
  p._start('SIVB');self.assertAlmostEqual(p.external_consumed_mass,.8);self.assertEqual(p.start_preparation.starts,1)
  self.assertAlmostEqual(p.mass+p.released_mass+p.external_consumed_mass,p.initial_mass,places=10)
 def test_unconfigured_commands_not_claimed_and_bad_source_atomic(self):
  p=SivbStartPreparation(engineering_configuration())
  for a in EXTRA_COMMANDS:self.assertFalse(p.command(a,0))
  p=SivbStartPreparation(config());before=p.snapshot()
  for f in (None,True,-1,float('nan')):
   with self.assertRaises(ValueError):p.advance(.02,.003,f)
   self.assertEqual(p.snapshot(),before)
 def test_extra_contacts_power_loss_retention_and_failed_actuation(self):
  for address,(name,level) in EXTRA_COMMANDS.items():
   if not level:continue
   c=config();c['hardware']=dict(powered=False,failed=[]);p=SivbStartPreparation(c)
   p.command(address,0);p.hardware['powered']=True;self.assertFalse(p.actual(name))
   p.command(address,0);self.assertTrue(p.actual(name));p.hardware['powered']=False;self.assertFalse(p.actual(name))
   p.hardware['powered']=True;self.assertTrue(p.actual(name)) # explicitly retained contact estimate
   p.hardware['failed']=[name];self.assertFalse(p.actual(name))
 def test_failed_vent_does_not_lose_gas_and_failed_second_burn_blocks_restart(self):
  c=config();c['hardware']=dict(powered=True,failed=['tank_vent']);p=SivbStartPreparation(c);p.command(0o177,0)
  r=p.advance(.02,.003,10.);self.assertEqual(r['vented_kg'],0.);self.assertEqual(p.charge,1.)
  p.command(0o151,.02);p.start();p.charge=1.;p.command(0o103,.02);p.hardware['failed']=['second_burn','tank_vent']
  with self.assertRaisesRegex(ValueError,'second-burn'):p.start()
  self.assertEqual(p.starts,1);self.assertAlmostEqual(p.spent_kg,.8)
 def test_duplicate_fault_definition_rejected(self):
  c=config();c['hardware']=dict(powered=True,failed=['tank_vent','tank_vent'])
  with self.assertRaisesRegex(ValueError,'unique'):SivbStartPreparation(c)
if __name__=='__main__':unittest.main()
