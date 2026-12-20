import copy,unittest
from saturn_injection_validation import assess

def fixture():
 stops=[dict(burn_number=n,reason='selector',engines=[0],seconds=t) for n,t in ((1,700),(2,12000))]
 return dict(passed=True,model_source_sha256={'model.py':'fixture'},plant=dict(seconds=12020,fault=None,
  propulsion=dict(fault=None,aft_interstage_released=True,events=[dict(kind='engine_start',stage='SIVB')]*2,
  stages=dict(SIC={'attached':False},SII={'attached':False},SIVB=dict(starts=2,shutdowns=stops,fuel=10.,oxidizer=20.,commands=[False],fractions=[0.])))))

class InjectionValidationTests(unittest.TestCase):
 def test_complete_discrete_contract_does_not_claim_historical_validation(self):
  r=assess(fixture());self.assertTrue(r['passed']);self.assertFalse(r['historical_trajectory_validated'])
 def test_late_selector_after_exhaustion_is_not_success(self):
  r=fixture();s=r['plant']['propulsion']['stages']['SIVB'];s['shutdowns'].insert(1,dict(burn_number=2,reason='propellant_exhaustion',engines=[0],seconds=11900))
  self.assertFalse(assess(r)['passed'])
 def test_partial_healthy_run_not_injection(self):
  r=fixture();r['plant']['propulsion']['stages']['SIVB']['starts']=1
  self.assertFalse(assess(r)['passed'])
 def test_later_navigation_fault_preserves_cutoffs_but_never_passes(self):
  evidence=fixture();evidence['navigation']={'fault':'middle pivot exceeds limit'}
  r=assess(dict(passed=False,error='middle pivot exceeds limit',validation_context=evidence))
  self.assertFalse(r['passed']);self.assertFalse(r['checks']['healthy_navigation'])
  self.assertTrue(r['checks']['two_original_cutoffs']);self.assertTrue(r['checks']['post_injection_coast'])
  self.assertEqual(r['run_error'],'middle pivot exceeds limit')
 def test_failed_missing_or_empty_evidence_rejected(self):
  for r in ({},{'passed':True},dict(fixture(),passed=False)):
   self.assertFalse(assess(r)['passed'])
  for k in ('fuel','oxidizer'):
   r=fixture();r['plant']['propulsion']['stages']['SIVB'][k]=0
   self.assertFalse(assess(r)['passed'])

if __name__=='__main__':unittest.main()
