import unittest,copy
from lm_descent_entry import procedure,assess
from procedure_schedule import validate

class DescentEntryTests(unittest.TestCase):
 def test_both_procedures_use_only_hardware_inputs(self):
  for warm in (False,True):
   p=procedure(warm);validate(p)
   self.assertEqual(len(p['checks']),9)
   self.assertTrue(all(e['action']=='input' and e['computer']=='LM' and e['address'] in (0o15,0o30) for e in p['events']))
 def test_warm_case_has_original_imu_wait(self):
  p=procedure(True)
  self.assertEqual(p['events'][0]['address'],0o30)
  self.assertGreaterEqual(p['events'][1]['at']-p['events'][0]['at'],110)
 def report(self):
  return dict(passed=True,final_computers={'LM':{'state':dict(dsky=dict(verb='05',noun='09',registers=[' 00210']),pgns_initialization=dict(reference_matrix_valid=0),throttle=dict(positive=0,negative=0,active=0))}})
 def test_alarm_and_inactive_throttle_are_required(self):
  report=self.report();self.assertTrue(assess(report)['passed'])
  for field,value in (('positive',1),('negative',1),('active',1)):
   bad=copy.deepcopy(report);bad['final_computers']['LM']['state']['throttle'][field]=value
   self.assertFalse(assess(bad)['passed'])
  self.assertFalse(assess(report,warm=True)['passed'])
 def test_missing_evidence_and_failed_procedure_cannot_pass(self):
  self.assertFalse(assess({})['passed'])
  r=self.report();r['passed']=False;self.assertFalse(assess(r)['passed'])
 def test_aligned_fixture_retains_original_p51_inputs(self):
  p=procedure(aligned=True);validate(p)
  self.assertEqual(p['checks'][-9]['equals'],1)
  self.assertTrue(any(e['address']==0o16 for e in p['events']))
  with self.assertRaises(ValueError):procedure(warm=True,aligned=True)
 def test_aligned_alarm_requires_original_validity_flag(self):
  r=self.report();state=r['final_computers']['LM']['state'];state['dsky']['registers']=[' 21406']
  self.assertFalse(assess(r,aligned=True)['passed'])
  state['pgns_initialization']['reference_matrix_valid']=1
  self.assertTrue(assess(r,aligned=True)['passed'])
 def test_interlock_pass_never_claims_flight_readiness(self):
  r=assess(self.report());self.assertFalse(r['flight_ready']);self.assertFalse(r['full_mission_validated'])
if __name__=='__main__':unittest.main()
