import copy,json,unittest
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace as NS
from guidance_recovery_gate import assess
from lunar_environment import LunarEnvironment

class RecoveryGateTests(unittest.TestCase):
 def setUp(self):
  f=json.loads((Path(__file__).parent/'fixtures/physical_recovery_gate.json').read_text());v=f['vehicle'];self.proof=f['proof']
  self.plant=NS(guidance_quarantine=v['guidance_quarantine'],elapsed=v['seconds'],attitude=v['body_to_inertial'],stable=v['stable_to_inertial'],rate=v['body_rate_rad_s'],position=v['position_m'],velocity=v['velocity_m_s'],engine=v['engine_on'],mu=f['mu'],flight_services=NS(power_available=True,power_interrupted=False,can_sustain_guidance=lambda dt:True),ags_atca=NS(config=v['atca_configuration'],mode='attitude_hold'),rcs=NS(fuel=v['rcs_fuel'],enabled=True))
 def reject(self):
  before=copy.deepcopy(self.plant.__dict__)
  self.assertFalse(assess(self.plant,self.proof)['passed'])
  with self.assertRaises(ValueError):LunarEnvironment.reconnect_guidance(self.plant,self.proof)
  self.assertEqual(before,self.plant.__dict__)
 def test_actual_recovery_readbacks_pass(self):
  self.assertTrue(assess(self.plant,self.proof)['passed'],assess(self.plant,self.proof))
  LunarEnvironment.reconnect_guidance(self.plant,self.proof)
  self.assertFalse(hasattr(self.plant,'guidance_quarantine'));self.assertEqual(len(self.plant.guidance_recovery_history),1)
 def test_stale_proof(self):self.proof['seconds']-=.02;self.reject()
 def test_unpowered_supply(self):self.plant.flight_services.power_available=False;self.reject()
 def test_interrupted_supply(self):self.plant.flight_services.power_interrupted=True;self.reject()
 def test_failed_atca(self):self.plant.ags_atca.config['failed']=True;self.reject()
 def test_unpowered_atca(self):self.plant.ags_atca.config['powered']=False;self.reject()
 def test_wrong_physical_mode(self):self.plant.ags_atca.mode='auto';self.reject()
 def test_disabled_jets(self):self.plant.rcs.enabled=False;self.reject()
 def test_active_translation_contact(self):self.proof['lm']['input31']&=~0o100;self.reject()
 def test_wrong_authority(self):self.proof['lm']['channel30']&=~0o1000;self.reject()
 def test_empty_rcs(self):self.plant.rcs.fuel=0;self.reject()
 def test_insufficient_sensor_history(self):self.proof['sensor_samples']=49;self.reject()
 def test_stale_transfer(self):self.proof['transfer']['complete_at']=0;self.reject()
 def test_armed_engine(self):self.proof['lm']['channel30']&=~0o4;self.reject()
 def test_invalid_reference(self):self.proof['lm']['pgns_initialization']['reference_matrix_valid']=0;self.reject()
 def test_unaligned_ags(self):self.proof['ags_mode']=49152;self.reject()
 def test_counter_mismatch(self):self.proof['ags_angles'][0]+=4;self.reject()
 def test_unsafe_rates(self):self.plant.rate[0]=.021;self.reject()
 def test_bad_matrix(self):self.proof['matrix'][0]+=.1;self.reject()
 def test_wrong_clock_zero(self):self.proof['ags_k_seconds']=0;self.reject()
 def test_unbounded_epoch_rejected_without_propagation(self):self.proof['navigation_epoch']=1e100;self.reject()
 def test_nonfinite_epoch(self):self.proof['navigation_epoch']=float('nan');self.reject()
 def test_stale_navigation(self):self.proof['load_epoch']-=400;self.reject()
 def test_bad_navigation(self):self.proof['navigation_state'][0]+=1000;self.reject()
 def test_extra_navigation_element(self):self.proof['navigation_state'].append(0);self.reject()
 def test_missing_evidence(self):self.proof={};self.reject()
 def test_incorrect_original_clock_readback(self):self.proof['k_display']['registers'][2]='+00301';self.reject()
 def test_invalid_outage_envelope_rejected_before_propagation(self):
  for duration in (0,60,float('nan'),float('inf'),1e100):
   self.setUp();q=self.plant.guidance_quarantine;next(e for e in q['events'] if e['event']=='guidance_supply_switch_on')['seconds']=q['isolated_at_s']+duration;self.proof['ags_k_seconds']=duration
   with self.subTest(duration=duration),patch('guidance_recovery_gate.propagate',side_effect=AssertionError('must not propagate')):self.reject()
 def test_fractional_scheduler_outage_rejected_before_propagation(self):
  q=self.plant.guidance_quarantine;next(e for e in q['events'] if e['event']=='guidance_supply_switch_on')['seconds']=q['isolated_at_s']+.03;self.proof['ags_k_seconds']=.03
  with patch('guidance_recovery_gate.propagate',side_effect=AssertionError('must not propagate')):self.reject()
 def test_ambiguous_restoration_is_rejected(self):
  q=self.plant.guidance_quarantine;q['events'].append(copy.deepcopy(next(e for e in q['events'] if e['event']=='guidance_supply_switch_on')));self.reject()
 def test_missing_sensor_delivery_is_rejected(self):self.proof.pop('sensor_delivery');self.reject()
 def test_each_stale_or_short_sensor_path_rejected(self):
  for group in ('cdu','pipa','asa','asa_gyro'):
   for field,value in (('samples',49),('last_seconds',0)):
    self.setUp();self.proof['sensor_delivery'][group][field]=value
    with self.subTest(group=group,field=field):self.reject()
 def test_each_stuck_output_contact_rejects_reconnection(self):
  for kind in ('stuck_on','stuck_off'):
   for bank in range(2):
    for bit in range(8):
     self.setUp();mask=[0,0];mask[bank]=1<<bit;self.plant.ags_atca.config['output_faults']={kind:mask}
     with self.subTest(kind=kind,bank=bank,bit=bit):self.reject()
 def test_each_stuck_mode_contact_rejects_reconnection(self):
  for mode in ('stuck_auto','stuck_attitude_hold'):
   self.setUp();self.plant.ags_atca.config['mode_fault']=mode
   with self.subTest(mode=mode):self.reject()
 def test_each_crew_isolation_contact_rejects_reconnection(self):
  for bit in range(8):
   self.setUp();self.proof['lm']['channel32']&=~(1<<bit)
   with self.subTest(bit=bit):self.reject()
if __name__=='__main__':unittest.main()



