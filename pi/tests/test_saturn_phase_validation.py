import copy,json,unittest
from pathlib import Path
from saturn_phase_validation import assess

class PhaseValidationTests(unittest.TestCase):
    def setUp(self):self.record=json.loads((Path(__file__).parent/'fixtures/sf3-v17-excerpt.json').read_text())
    def test_complete_model_execution_does_not_claim_calibration_or_cfs(self):
        result=assess(self.record);self.assertTrue(result['passed'])
        for key in ('physical_calibration_verified','historical_trajectory_validated','cfs_parity_verified'):self.assertFalse(result[key])
    def test_failed_run_and_changed_image_rejected(self):
        for change in ('failed','image','navigation'):
            r=copy.deepcopy(self.record)
            if change=='failed':r['passed']=False
            elif change=='image':r['profile']['preserved_archived_words']-=1
            else:r['navigation']['fault']='bad alignment'
            self.assertFalse(assess(r)['passed'],change)
    def test_readiness_deficits_and_missing_records_fail(self):
        for change in ('settled','chill','charge','missing','time','config'):
            r=copy.deepcopy(self.record);p=r['plant']['propulsion']['start_preparation'];e=[x for x in p['events'] if x.get('number')==2][0]
            if change=='settled':e['settled']=.01
            elif change=='chill':e['chill'][1]=float('nan')
            elif change=='charge':e['remaining_charge']=-.1
            elif change=='missing':p['events'].remove(e)
            elif change=='time':e['seconds']+=1
            else:p['configuration']['minimum_settled']=0
            self.assertFalse(assess(r)['passed'],change)
    def test_missing_coast_mechanisms_fail(self):
        for change in ('pump','ullage','attitude','vent','mass'):
            r=copy.deepcopy(self.record);p=r['plant']['propulsion']
            if change=='pump':p['start_preparation']['events']=[e for e in p['start_preparation']['events'] if e.get('contact')!='lox_pump']
            elif change=='ullage':p['events']=[e for e in p['events'] if e['kind']!='ullage_on_2']
            elif change=='attitude':p['ullage']['engines'][0]['attitude'][0]['impulse']=0
            elif change=='vent':p['continuous_vent']['events']=[]
            else:p['continuous_vent']['vented_kg']=0
            self.assertFalse(assess(r)['passed'],change)
    def test_incomplete_phase_evidence_is_not_a_pass(self):
        for key in ('start_preparation','continuous_vent','ullage'):
            r=copy.deepcopy(self.record);r['plant']['propulsion'][key]=None
            self.assertFalse(assess(r)['passed'],key)

if __name__=='__main__':unittest.main()
