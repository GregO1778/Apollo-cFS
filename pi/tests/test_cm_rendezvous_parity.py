import copy
import unittest
from run_cm_rendezvous_cfs_acceptance import compare_runs,FIELDS,CPU_FIELDS

class ParityTests(unittest.TestCase):
 def fixture(self):
  r={k:[1,2,3] for k in FIELDS}
  for p in ('burn_state','state'):r[p]={k:0 for k in CPU_FIELDS}
  return r
 def test_transport_metadata_does_not_hide_machine_equality(self):
  a=self.fixture();b=copy.deepcopy(a)
  a['state']['environment']='Native bench';b['state']['transport']='cFS'
  self.assertTrue(all(compare_runs(a,b).values()))
 def test_missing_required_cpu_field_fails_even_if_missing_on_both_sides(self):
  a=self.fixture();del a['state']['pc']
  self.assertFalse(compare_runs(a,a)['state.pc'])
 def test_final_cpu_and_physics_mismatches_are_reported_separately(self):
  a=self.fixture();b=copy.deepcopy(a);b['state']['pc']=1;b['plant']=[4]
  result=compare_runs(a,b)
  self.assertFalse(result['state.pc']);self.assertFalse(result['plant'])
  self.assertTrue(result['burn_state.pc'])
 def test_unsigned_host_sign_extension_preserves_all_sixteen_register_bits(self):
  a=self.fixture();b=copy.deepcopy(a)
  a['state']['a']=50321;b['state']['a']=4294952081
  self.assertTrue(compare_runs(a,b)['state.a'])
  b['state']['a']=50321 ^ 0x8000
  self.assertFalse(compare_runs(a,b)['state.a'])
  b['state']['a']=50321 | 0x10000
  self.assertFalse(compare_runs(a,b)['state.a'])

 def test_optional_braking_must_match_and_cannot_be_omitted(self):
  a=self.fixture();b=copy.deepcopy(a);a['terminal_braking']={'passed':True,'fuel_used_kg':10.}
  self.assertFalse(compare_runs(a,b)['terminal_braking'])
  b['terminal_braking']=copy.deepcopy(a['terminal_braking'])
  self.assertTrue(compare_runs(a,b)['terminal_braking'])
  b['terminal_braking']['fuel_used_kg']=11.
  self.assertFalse(compare_runs(a,b)['terminal_braking'])
