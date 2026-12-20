from pathlib import Path
import sys,json,gzip,unittest,copy
A=Path(__file__).resolve().parents[1];sys.path.insert(0,str(A))
from escape_crew_margin import diagnose
class MarginTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.flight=json.loads(gzip.decompress((A/'tests/fixtures/early-crew-failure-20261113.json.gz').read_bytes()))
 def test_terminal_failure_is_not_a_pass_for_correct_inhibition(self):
  r=diagnose(self.flight);self.assertTrue(r['evidence_valid']);self.assertFalse(r['passed']);self.assertEqual(r['status'],'failed_terminal');self.assertAlmostEqual(r['longest_verified_hold_s'],3.747269531249998);self.assertAlmostEqual(r['hold_shortfall_s'],6.252730468750002)
 def test_corrupt_derived_hold_rejected(self):
  p=copy.deepcopy(self.flight);p['escape']['tower_jettison']['simulated_crew_qualification']['observations'][-1]['stable_since_s']=0.;self.assertFalse(diagnose(p)['evidence_valid'])
 def test_changed_policy_rejected(self):
  p=copy.deepcopy(self.flight);p['escape']['tower_jettison']['simulated_crew_qualification']['configuration']['hold_s']=3.;self.assertFalse(diagnose(p)['evidence_valid'])
 def test_missing_evidence_rejected(self):self.assertEqual(diagnose({})['status'],'invalid_evidence')
 def test_invalid_limits_rejected(self):
  for v in (True,0.,-1.,float('nan'),float('inf'),'10'):
   with self.subTest(value=v):
    p=copy.deepcopy(self.flight);p['escape']['tower_jettison']['simulated_crew_qualification']['configuration']['hold_s']=v;self.assertFalse(diagnose(p)['evidence_valid'])
 def test_forged_qualification_rejected(self):
  p=copy.deepcopy(self.flight);p['escape']['tower_jettison']['simulated_crew_qualification']['qualified_at']=60.;self.assertFalse(diagnose(p)['evidence_valid'])
 def test_airborne_case_remains_in_progress(self):
  p=copy.deepcopy(self.flight)
  for b in p['released_bodies']:b['terminal']=False
  r=diagnose(p);self.assertEqual(r['status'],'in_progress');self.assertFalse(r['passed'])
 def test_input_not_mutated(self):
  p=copy.deepcopy(self.flight);diagnose(p);self.assertEqual(p,self.flight)
 def test_known_complete_recovery_passes(self):
  saved=json.loads(gzip.decompress((A/'tests/fixtures/crew-damping-native.json.gz').read_bytes()))
  r=diagnose(saved['full']);self.assertTrue(r['passed'],r);self.assertEqual(r['status'],'passed');self.assertEqual(r['hold_shortfall_s'],0.)
 def test_known_airborne_recovery_is_not_completion(self):
  saved=json.loads(gzip.decompress((A/'tests/fixtures/crew-damping-native.json.gz').read_bytes()))
  r=diagnose(saved['partial']);self.assertTrue(r['evidence_valid']);self.assertFalse(r['passed']);self.assertEqual(r['status'],'in_progress')
 def test_observation_gap_cannot_inherit_hold(self):
  p=copy.deepcopy(self.flight);q=p['escape']['tower_jettison']['simulated_crew_qualification'];end=q['observations'][-1];q['observations']=[r for r in q['observations'] if r['seconds']<end['seconds']-.05]+[end];self.assertFalse(diagnose(p)['evidence_valid'])
 def test_nonfinite_physical_evidence_rejected(self):
  p=copy.deepcopy(self.flight);p['escape']['tower_jettison']['simulated_crew_qualification']['observations'][-1]['air_velocity_m_s'][0]=float('inf');self.assertFalse(diagnose(p)['evidence_valid'])
 def test_both_policy_copies_cannot_relax_acceptance(self):
  saved=json.loads(gzip.decompress((A/'tests/fixtures/crew-damping-native.json.gz').read_bytes()))
  for key,value in [('hold_s',9.),('maximum_angle_deg',6.),('maximum_rate_rad_s',.1),('minimum_airspeed_m_s',.5)]:
   with self.subTest(key=key):
    p=copy.deepcopy(saved['full']);p['escape']['tower_jettison']['simulated_crew_qualification']['configuration'][key]=value;p['escape']['configuration']['tower_jettison']['simulated_crew_qualification'][key]=value;self.assertFalse(diagnose(p)['evidence_valid'])
 def test_command_exit_codes_and_saved_reports(self):
  import tempfile
  from escape_crew_margin import main
  saved=json.loads(gzip.decompress((A/'tests/fixtures/crew-damping-native.json.gz').read_bytes()))
  with tempfile.TemporaryDirectory() as directory:
   d=Path(directory);source=d/'input.json';output=d/'report.json'
   for value,expected,status in [(self.flight,1,'failed_terminal'),(saved['full'],0,'passed'),({},2,'invalid_evidence')]:
    with self.subTest(status=status):
     source.write_text(json.dumps(value),encoding='utf-8');self.assertEqual(main([str(source),'--output',str(output)]),expected);self.assertEqual(json.loads(output.read_text())['status'],status)
if __name__=='__main__':unittest.main()




