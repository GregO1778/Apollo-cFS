import copy,json,unittest
from pathlib import Path
from ces_feedback_evidence import assess,REMAINING_CASES
class RemainingFeedbackTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ces_feedback_remaining.json').read_text())
 def test_all_ten_source_contact_polarities(self):
  self.assertEqual(set(self.flights),set(REMAINING_CASES))
  for case,f in self.flights.items():
   with self.subTest(case=case):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_inhibition_real_dps_and_crew_edges_are_mandatory(self):
  for kind in ('inhibited_burn','dps_load','dps_manual','dps_fuel','abort_edge','restored_fault'):
   with self.subTest(kind=kind):
    case='ces-feedback-followup-on' if kind=='inhibited_burn' else 'ces-feedback-abort-off' if kind=='abort_edge' else 'ces-feedback-dps_on-off'
    f=copy.deepcopy(self.flights[case])
    if kind=='inhibited_burn':f['final']['ascent_engine']['burned_kg']=1
    if kind=='dps_load':f['final']['configuration']['attached_stage']['fuel_kg']=0
    if kind=='dps_manual':
     for r in f['trace']:
      if r['vehicle']['engine_on'] and r['vehicle']['propulsion_attachment']['owner']=='attached-stage':r['vehicle']['descent_engine']['manual_throttle_active']=False
    if kind=='dps_fuel':f['final']['propulsion_attachment']['stage_fuel_kg']=50
    if kind=='abort_edge':f['commands']=[e for e in f['commands'] if e.get('event')!='crew_abort_contact']
    if kind=='restored_fault':f['feedback_trace'][-1]['faults']=None
    self.assertFalse(assess(f)['passed'])
if __name__=='__main__':unittest.main()
