import copy,math,unittest
from sivb_tank_vents import SivbTankVents,TankVent,COMMANDS
from sivb_lox_pressure import SivbLoxPressure,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration

def valve():return dict(initial_open_fraction=0.,travel_tau_s=.05,conductance_kg_s_pa=1e-5,powered=True,failed_coils=[],stuck=False,provenance='Synthetic response; mechanically retained latch and close dominance estimate')
def config(fuel=100.):return dict(initial_fuel_kg=fuel,initial_lh2_gas_kg=2.,initial_ullage_m3=1.,liquid_density_kg_m3=70.,temperature_k=30.,gas_constant_j_kg_k=4124.,minimum_feed_pa=100000.,ambient_pa=0.,lh2=valve(),lox=valve(),provenance='Synthetic isothermal LH2 and shared helium vent conductance; zero resultant vent estimate')

class TankVentTests(unittest.TestCase):
 def test_coil_release_latch_and_close_are_distinct(self):
  v=TankVent(valve());v.command('open',True);v.integral(.02);v.command('open',False)
  self.assertEqual(v.target,0.)
  v.command('open',True);v.command('latch',True);v.command('open',False);v.command('latch',False)
  self.assertTrue(v.latched);self.assertEqual(v.target,1.)
  v.command('close',True);self.assertFalse(v.latched);self.assertEqual(v.target,0.)
  v.command('close',False);self.assertEqual(v.target,0.)
 def test_conflict_close_dominance_fault_and_power_hold(self):
  v=TankVent(valve());v.command('open',True);v.command('close',True);self.assertEqual(v.target,0.)
  c=valve();c['failed_coils']=['close'];v=TankVent(c);v.command('open',True);v.command('close',True);self.assertEqual(v.target,1.)
  v.integral(.02);x=v.position;v.config['powered']=False;v.command('close',False);self.assertEqual(v.integral(.02),x*.02);self.assertEqual(v.position,x)
  c=valve();c['stuck']=True;v=TankVent(c);v.command('open',True);self.assertEqual(v.integral(.02),0.)
 def test_gas_decay_matches_analytic_and_refinement(self):
  values=[]
  for dt in (.02,.01,.005):
   p=SivbTankVents(config());l=SivbLoxPressure(estimate(200.));initial=l.tank+p.gas;p.command(0o126,0);p.command(0o114,0)
   for i in range(round(1/dt)):
    t=(i+1)*dt;l.advance(t,200.);p.advance(t,100.,l)
   area=1-.05*(1-math.exp(-20));expected=2*math.exp(-1e-5*4124*30*area)
   self.assertAlmostEqual(p.gas,expected,places=12);self.assertAlmostEqual(p.vented+p.gas+l.tank,initial,places=12)
   values.append(p.gas)
  self.assertLess(max(values)-min(values),1e-12)
 def test_external_pressure_prevents_unphysical_inflow_or_negative_gas(self):
  p=SivbTankVents(config());l=SivbLoxPressure(estimate(200.));p.command(0o126,0);p.command(0o114,0);before=(p.gas,l.tank)
  l.advance(.02,200.);self.assertEqual(p.advance(.02,100.,l,1e9),0.)
  self.assertEqual((p.gas,l.tank),before)
 def test_invalid_boundary_or_inventory_does_not_commit_valves_or_shared_gas(self):
  p=SivbTankVents(config());l=SivbLoxPressure(estimate(200.));p.command(0o126,0);before=p.snapshot();gas=l.tank
  for t,f in ((True,100.),(.01,100.),(.02,101.),(.03,100.)):
   with self.assertRaises(ValueError):p.advance(t,f,l)
   self.assertEqual(p.snapshot(),before);self.assertEqual(l.tank,gas)
 def test_actual_venting_changes_mass_and_stops_underpressurized_engine(self):
  c=bench_configuration();s=c['stages']['SIVB'];s['lox_pressure']=estimate(s['oxidizer_kg']);s['tank_vents']=config(s['fuel_kg']);p=SaturnPropulsion(c)
  s=p.stages['SIVB'];s['commands']=[True];s['starts']=1;s['cutoff_enabled']=True
  p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o126));initial=p.mass
  for i in range(200):p.advance((i+1)*.02)
  s=p.stages['SIVB'];self.assertFalse(s['tank_vents'].feed_available);self.assertTrue(s['engine_out_sent']);self.assertLess(p.mass,initial)
  self.assertAlmostEqual(p.mass+p.released_mass+p.external_consumed_mass+sum(x['burned'] for x in p.stages.values()),p.initial_mass,places=8)
  self.assertNotIn('SIVB/126',p.unmodeled)
 def test_all_source_coils_route_without_fabricating_ownership_when_absent(self):
  for address in COMMANDS:
   c=bench_configuration();s=c['stages']['SIVB'];s['lox_pressure']=estimate(s['oxidizer_kg']);s['tank_vents']=config(s['fuel_kg']);p=SaturnPropulsion(c)
   p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=address));self.assertNotIn('SIVB/'+format(address,'03o'),p.unmodeled)
   p=SaturnPropulsion(bench_configuration());p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=address));self.assertIn('SIVB/'+format(address,'03o'),p.unmodeled)
if __name__=='__main__':unittest.main()
