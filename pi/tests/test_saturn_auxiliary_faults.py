"""Analytic, finite-inventory and coupled checks for remaining auxiliary faults."""
import copy,math,unittest
from saturn_ullage import SaturnUllage
from saturn_jettison import UllageJettison
from sivb_continuous_vent import ContinuousVent
from test_saturn_ullage import configuration as ullage
from test_saturn_jettison import circuit,advance
from test_sivb_continuous_vent import configuration as vent
from test_saturn_aps import configuration as aps
from saturn_flight import SaturnFlight

def ullage_hardware():return dict(powered=True,failed_closed=[],failed_open=[],provenance='Independent valve fault test')
def pyro_hardware():return dict(powered=True,failed_charge=False,failed_fire=False,shorted_charge=False,shorted_fire=False,provenance='Independent contact fault test')
def vent_hardware():return dict(powered=True,failed_coils=[],stuck=dict(orifice='healthy',override='healthy'),provenance='Independent latched valve test')

class AuxiliaryFaultTests(unittest.TestCase):
 def test_ullage_supply_loss_decay_and_retained_request_recovery(self):
  c=ullage()['propulsion']['ullage'];c[0]['hardware']=ullage_hardware();p=SaturnUllage(c);p.command(0o136);p.advance(.02)
  e=p.engines[0];fraction=e['fraction'];before=e['impulse'];e['config']['hardware']['powered']=False;p.advance(.02)
  expected=fraction*e['config']['fall_s']*(1-math.exp(-.02/e['config']['fall_s']))*e['config']['thrust_n']
  self.assertAlmostEqual(e['impulse']-before,expected,places=14);self.assertTrue(e['command']);self.assertFalse(p.snapshot()['engines'][0]['actual_drives'][0])
  low=e['fraction'];e['config']['hardware']['powered']=True;p.advance(.02);self.assertGreater(e['fraction'],low);self.assertAlmostEqual(p.mass+p.burned,p.initial_mass,places=12)
 def test_stuck_open_uncommanded_jet_exhausts_only_its_shared_tank(self):
  c=aps()['propulsion']['ullage'];c[0]['propellant_kg']=1e-8;c[0]['hardware']=dict(ullage_hardware(),powered=False,failed_open=[2]);p=SaturnUllage(c);other=p.engines[1]['propellant'];p.advance(.02)
  self.assertEqual(p.engines[0]['propellant'],0);self.assertEqual(p.engines[1]['propellant'],other);self.assertEqual(p.engines[0]['burned'],0);self.assertGreater(p.engines[0]['attitude'][1]['impulse'],0)
  self.assertAlmostEqual(p.burned,1e-8,places=14)
 def test_failed_closed_valve_blocks_requested_ullage(self):
  c=ullage()['propulsion']['ullage'];c[0]['hardware']=dict(ullage_hardware(),failed_closed=[0]);p=SaturnUllage(c);p.command(0o136);p.command(0o66);p.advance(.02)
  self.assertEqual(p.engines[0]['impulse'],0);self.assertGreater(p.engines[1]['impulse'],0)
 def test_cvs_latch_survives_power_loss_but_new_commands_do_not(self):
  c=vent();c['hardware']=vent_hardware();p=ContinuousVent(c);p.command(0o12,0);p.command(0o145,0);p.config['hardware']['powered']=False;p.command(0o131,0)
  self.assertTrue(p.open);self.assertAlmostEqual(p.advance(1.,10.),.195)
  p.config['hardware']['powered']=True;self.assertTrue(p.open);p.command(0o131,1.);self.assertFalse(p.open)
 def test_cvs_failed_coil_and_mechanical_jams_affect_real_discharge(self):
  for fault in ('coil','closed','open'):
   c=vent();c['hardware']=vent_hardware()
   if fault=='coil':c['hardware']['failed_coils']=['orifice_open_on']
   elif fault=='closed':c['hardware']['stuck']['override']='closed'
   else:c['hardware']['stuck']=dict(orifice='open',override='open');c['hardware']['powered']=False
   p=ContinuousVent(c)
   if fault!='open':p.command(0o12,0);p.command(0o145,0)
   self.assertEqual(p.advance(1.,.01),.01 if fault=='open' else 0.)
 def test_jettison_leak_during_outage_and_no_lost_command_replay(self):
  c=circuit();c['hardware']=pyro_hardware();p=UllageJettison(c);p.command(0o144);advance(p,.2);v=p.voltage;p.config['hardware']['powered']=False;p.command(0o32);advance(p,.3)
  self.assertAlmostEqual(p.voltage,v*math.exp(-.1/p.leak_tau),places=12);self.assertIsNone(p.fired_at)
  p.config['hardware']['powered']=True;advance(p,.32);self.assertIsNone(p.fired_at)
  p.command(0o32);self.assertIsNotNone(p.fired_at);p.config['hardware']['powered']=False;advance(p,.34);self.assertTrue(p.released)
 def test_jettison_failed_fire_retains_energy_short_can_fire_without_command(self):
  c=circuit();c['hardware']=dict(pyro_hardware(),failed_fire=True);p=UllageJettison(c);p.command(0o144);p.command(0o32);advance(p,.4);self.assertFalse(p.released);self.assertGreater(p.voltage,p.threshold)
  c=circuit();c['hardware']=dict(pyro_hardware(),shorted_charge=True,shorted_fire=True);p=UllageJettison(c);advance(p,.4);self.assertTrue(p.released);self.assertFalse(p.charge);self.assertFalse(p.fire)
 def test_mode_contact_faults_do_not_reset_other_contact(self):
  c=aps();c['aps_control']['mode_contacts']=dict(powered=True,failed_open=[0],shorted=[],provenance='Explicit redundant relay test');p=SaturnFlight(c);a=p.aps
  a.consume_selector(dict(stage_mask=0o40000000,address=0o43,cycle=0),0);self.assertEqual(a.actual_contacts(),[False,False])
  a.consume_selector(dict(stage_mask=0o40000000,address=0o4,cycle=0),0);self.assertEqual(a.actual_contacts(),[False,True])
  a.config['mode_contacts']['powered']=False;a.consume_selector(dict(stage_mask=0o40000000,address=0o24,cycle=0),0);self.assertEqual(a.actual_contacts(),[False,False])
  a.config['mode_contacts']['powered']=True;self.assertEqual(a.actual_contacts(),[False,True])
 def test_coupled_failed_ullage_changes_force_rate_and_mass(self):
  c=ullage();c['propulsion']['ullage'][0]['hardware']=dict(ullage_hardware(),failed_closed=[0]);p=SaturnFlight(c);p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o136))
  mass=p.propulsion.mass;p.advance(.02);self.assertEqual(p.propulsion.ullage.burned,0);self.assertEqual(p.propulsion.mass,mass);self.assertEqual(p.force,[0.,0.,0.])
 def test_contradictory_and_malformed_faults_rejected(self):
  c=ullage()['propulsion']['ullage'];c[0]['hardware']=dict(ullage_hardware(),failed_closed=[0],failed_open=[0])
  with self.assertRaisesRegex(ValueError,'Contradictory'):SaturnUllage(c)
  c=circuit();c['hardware']=dict(pyro_hardware(),failed_fire=True,shorted_fire=True)
  with self.assertRaisesRegex(ValueError,'Contradictory'):UllageJettison(c)
  c=vent();c['hardware']=dict(vent_hardware(),powered=1)
  with self.assertRaises(ValueError):ContinuousVent(c)

if __name__=='__main__':unittest.main()
