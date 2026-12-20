import copy,unittest
from run_lm_retained_handoff_cfs_acceptance import compare
from run_cm_rendezvous_cfs_acceptance import CPU_FIELDS
class RetainedHandoffComparisonTests(unittest.TestCase):
 def sample(self):
  c={k:0 for k in CPU_FIELDS};h={k:0 for k in ('passed','checks','before','after','sensor_wait_s')};h.update(link={k:0 for k in ('boundaries','fault','phase','output_sha256','cm_cycles','lm_cycles')},cm_state=c,lm_state=copy.deepcopy(c))
  return {'flight':dict(trace=[],vehicle={},acceptance={},mission_context={},continuation=h)}
 def test_unsigned_sign_extension_preserves_all_register_bits(self):
  a=self.sample();b=copy.deepcopy(a)
  for n,v in (('cm_state',60482),('lm_state',49152)):
   a['flight']['continuation'][n]['a']=v;b['flight']['continuation'][n]['a']=v|0xffff0000
  self.assertTrue(all(compare(a,b).values()))
 def test_changed_accumulator_and_invalid_high_bits_are_rejected(self):
  for value in (1,0x12340000,True):
   a=self.sample();b=copy.deepcopy(a);b['flight']['continuation']['cm_state']['a']=value
   self.assertFalse(compare(a,b)['cm_state_a'])
 def test_missing_register_fails(self):
  a=self.sample();b=copy.deepcopy(a);del b['flight']['continuation']['lm_state']['a'];self.assertFalse(compare(a,b)['lm_state_a'])
if __name__=='__main__':unittest.main()
