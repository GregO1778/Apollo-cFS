import copy,json,math,unittest
from pathlib import Path
from escape_turnaround_evidence import assess
from escape_recovery_evidence import linear_conservation
class TurnaroundPhysicalEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.saved=json.loads((Path(__file__).parent/'fixtures/escape_turnaround_audit.json').read_text())
 def reject(self,change):
  p=copy.deepcopy(self.saved);change(p);self.assertFalse(assess(p)['passed'])
 def record(self,p):return p['escape']['tower_jettison']['record']
 def test_changed_separation_velocity_rejected_for_both_bodies_and_axes(self):
  for name in ('retained','released'):
   for axis in range(3):
    with self.subTest(body=name,axis=axis):self.reject(lambda p:self.record(p)[name]['velocity_m_s'].__setitem__(axis,self.record(p)[name]['velocity_m_s'][axis]+.001))
 def test_matching_forged_ledgers_do_not_hide_physical_disagreement(self):
  def change(p):
   for name in ('linear_momentum_before','linear_momentum_after'):self.record(p)[name][0]+=1.
  self.reject(change)
 def test_nonfinite_or_malformed_momentum_and_body_values_rejected(self):
  for value in (float('nan'),float('inf'),True):
   with self.subTest(value=value):
    self.reject(lambda p:self.record(p)['linear_momentum_before'].__setitem__(0,value))
    self.reject(lambda p:self.record(p)['retained']['velocity_m_s'].__setitem__(0,value))
    self.reject(lambda p:self.record(p)['retained'].__setitem__('mass_kg',value))
  for value in ([],[1.,2.],[1.,2.,3.,4.]):self.reject(lambda p:self.record(p).__setitem__('linear_momentum_after',value))
  for value in (0.,-1.):self.reject(lambda p:self.record(p)['retained'].__setitem__('mass_kg',value))
 def test_finite_inputs_with_overflowing_products_are_rejected(self):
  self.reject(lambda p:self.record(p)['retained'].__setitem__('mass_kg',1e308))
 def test_altered_gate_limits_rejected(self):
  self.reject(lambda p:p['escape']['tower_jettison']['simulated_crew_qualification']['configuration'].__setitem__('hold_s',.001))
 def test_missing_release_is_reported_without_false_delay_or_none_error(self):
  p=copy.deepcopy(self.saved);p['escape']['tower_jettison']['record']=None;p['escape']['tower_jettison']['released']=False
  result=assess(p);self.assertFalse(result['passed']);self.assertIn('Missing later physical separation',result['failures']);self.assertNotIn('Separation bypassed powered firing delay',result['failures']);self.assertFalse(any('NoneType' in x for x in result['failures']))
 def test_original_bench_remains_accepted(self):self.assertTrue(assess(self.saved)['passed'],assess(self.saved))
if __name__=='__main__':unittest.main()

