import copy,unittest
from test_saturn_injection_validation import fixture
from saturn_runtime_validation import assess,FIELDS,REQUIRED

def evidence():
    r=fixture();r['plant']['seconds']=13400.
    for k in FIELDS:r.setdefault(k,[])
    r['navigation']={'fault':None};r['configuration']={};r['navigation_configuration']={}
    s=dict(passed=True,sources_unchanged=True,checks=dict.fromkeys(REQUIRED,True),navigation_boundaries=670000,source_identity={'module.so':'a'*64},diagnostics=dict(commands_sent=10,commands_confirmed=10,recent_failures=[],automatic_retries=False))
    return r,copy.deepcopy(r),s

class RuntimeValidationTests(unittest.TestCase):
    def test_complete_parity_is_not_calibration(self):
        r=assess(*evidence());self.assertTrue(r['passed']);self.assertFalse(r['full_category_c_complete']);self.assertFalse(r['historical_trajectory_validated'])
    def test_short_run_and_missing_comparison_rejected(self):
        for kind in ('short','missing','source','retry','ack'):
            a,b,s=evidence()
            if kind=='short':a['plant']['seconds']=b['plant']['seconds']=12020
            elif kind=='missing':del s['checks']['original_state']
            elif kind=='source':s['source_identity']={}
            elif kind=='retry':s['diagnostics']['automatic_retries']=True
            else:s['diagnostics']['commands_confirmed']=9
            self.assertFalse(assess(a,b,s)['passed'],kind)
    def test_summary_cannot_hide_record_mismatch_or_exhaustion(self):
        a,b,s=evidence();b['plant']['position_m']=[1,2,3]
        self.assertFalse(assess(a,b,s)['passed'])
        a,b,s=evidence();a['plant']['propulsion']['stages']['SIVB']['fuel']=0;b=copy.deepcopy(a)
        self.assertFalse(assess(a,b,s)['passed'])
    def test_missing_evidence_fails_closed(self):
        self.assertFalse(assess({}, {}, {})['passed'])

if __name__=='__main__':unittest.main()
