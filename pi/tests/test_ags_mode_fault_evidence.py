import copy,json,unittest
from pathlib import Path
from ags_mode_fault_evidence import assess
class ModeEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.f=json.loads((Path(__file__).parent/'fixtures/mode_fault_flights.json').read_text())
 def reject(self,case,fn):
  f=copy.deepcopy(self.f[case]);fn(f);self.assertFalse(assess(f)['passed'])
 def test_recorded_flights(self):
  for f in self.f.values():self.assertTrue(assess(f)['passed'],assess(f))
 def test_mode_contact_mismatch(self):self.reject('mode-stuck-auto',lambda f:f['trace'][50].__setitem__('ags_discrete_inputs',0o777777))
 def test_ignored_disarm(self):self.reject('mode-stuck-auto',lambda f:f['trace'][70]['vehicle']['ascent_engine'].__setitem__('average_thrust_n',15000))
 def test_silently_repaired_switch(self):self.reject('mode-stuck-auto',lambda f:f['trace'][70]['vehicle']['ags_atca'].__setitem__('effective_mode','attitude_hold'))
 def test_hold_fault_cannot_stage(self):self.reject('mode-stuck-attitude-hold',lambda f:f['trace'][50]['vehicle']['stage_events'].append({}))
 def test_missing_disarm_event(self):self.reject('mode-stuck-auto',lambda f:f.__setitem__('commands',[e for e in f['commands'] if e.get('event')!='crew_disarms_stuck_auto']))
 def test_forged_clock(self):self.reject('mode-stuck-auto',lambda f:f['clock_evidence']['computers']['AGS'].__setitem__('end_cycles',0))
 def test_refilled_propellant(self):self.reject('mode-stuck-auto',lambda f:f['trace'][90]['vehicle'].__setitem__('fuel_kg',1000))
if __name__=='__main__':unittest.main()
