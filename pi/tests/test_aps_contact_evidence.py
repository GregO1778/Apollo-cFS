import copy,json,unittest
from pathlib import Path
from aps_contact_evidence import assess
class ContactEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.f=json.loads((Path(__file__).parent/'fixtures/aps_contact_flights.json').read_text())
 def reject(self,case,change):
  f=copy.deepcopy(self.f[case]);change(f);self.assertFalse(assess(f)['passed'])
 def test_recorded_flights(self):
  for f in self.f.values():self.assertTrue(assess(f)['passed'],assess(f))
 def test_fabricated_original_command(self):self.reject('aps-on-open',lambda f:f['trace'][50].__setitem__('actuator_ags_input',0))
 def test_fault_silently_repaired(self):self.reject('aps-off-open',lambda f:f['trace'][50]['vehicle']['ascent_engine']['command_contacts'].__setitem__('effective_off',True))
 def test_ignored_disarm(self):self.reject('aps-off-open',lambda f:f['trace'][90]['vehicle']['ascent_engine'].__setitem__('average_thrust_n',15000))
 def test_mode_switch_masks_failed_off(self):self.reject('aps-off-open',lambda f:f['trace'][50]['vehicle']['ags_atca'].__setitem__('effective_mode','attitude_hold'))
 def test_missing_failed_off_observation(self):self.reject('aps-off-open',lambda f:f.__setitem__('commands',[e for e in f['commands'] if e.get('event')!='off_contact_failed_to_cutoff']))
 def test_conflicting_contacts_not_reported(self):self.reject('aps-off-asserted',lambda f:f['trace'][50]['vehicle']['ascent_engine'].__setitem__('conflicting_commands',False))
 def test_refill(self):self.reject('aps-on-asserted',lambda f:f['trace'][50]['vehicle'].__setitem__('fuel_kg',1000))
 def test_forged_clock(self):self.reject('aps-on-open',lambda f:f['clock_evidence']['computers']['LM'].__setitem__('end_cycles',0))
if __name__=='__main__':unittest.main()
