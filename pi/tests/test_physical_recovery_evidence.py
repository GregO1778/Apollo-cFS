import copy,json,unittest
from pathlib import Path
from ags_physical_recovery_evidence import assess
class RecoveryEvidenceTests(unittest.TestCase):
 def setUp(self):self.f=json.loads((Path(__file__).parent/'fixtures/physical_recovery_evidence.json').read_text())
 def test_recorded_run(self):self.assertTrue(assess(self.f)['passed'],assess(self.f))
 def test_outage_endpoint_jump(self):self.f['outage'][7]['position_m'][0]+=1;self.assertFalse(assess(self.f)['passed'])
 def test_recovery_endpoint_jump(self):self.f['samples'][50]['vehicle']['position_m'][0]+=1;self.assertFalse(assess(self.f)['passed'])
 def test_refilled_propellant(self):self.f['final']['rcs']['fuel_kg']+=10;self.assertFalse(assess(self.f)['passed'])
 def test_no_control_activity(self):self.f['final']['ags_atca']['transitions']=self.f['before_connect']['ags_atca']['transitions'];self.assertFalse(assess(self.f)['passed'])
 def test_unsafe_engine_restart(self):self.f['final']['engine_on']=True;self.assertFalse(assess(self.f)['passed'])
 def test_incomplete_outage(self):self.f['outage'].pop(5);self.assertFalse(assess(self.f)['passed'])
 def test_unsafe_reconnected_rate(self):self.f['final']['body_rate_rad_s'][0]=.1;self.assertFalse(assess(self.f)['passed'])
 def test_false_clock_continuity(self):self.f['sequence_after']+=1;self.assertFalse(assess(self.f)['passed'])
 def test_missing_control_interval(self):self.f['control_steps'].pop(10);self.assertFalse(assess(self.f)['passed'])
 def test_false_recorded_force(self):self.f['control_steps'][100]['force_body_n'][0]+=1000;self.assertFalse(assess(self.f)['passed'])
 def test_computer_runs_during_outage(self):self.f['original_after_outage_cycles']['LM']+=1;self.assertFalse(assess(self.f)['passed'])
 def test_both_clock_records_forged(self):self.f['original_before_cycles']['LM']=0;self.f['original_after_outage_cycles']['LM']=0;self.assertFalse(assess(self.f)['passed'])
if __name__=='__main__':unittest.main()
