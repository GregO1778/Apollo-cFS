import copy,json,unittest
from pathlib import Path
from ags_combined_evidence import assess,BASES
from ags_combined_faults import CASES
from ags_powered_abort import execute
class CombinedRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_combined_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_six_complete_original_flights(self):
  self.assertEqual(CASES,BASES);self.assertEqual(set(self.flights),set(CASES))
  for case,f in self.flights.items():
   with self.subTest(case=case):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_recovery_corruptions_are_rejected(self):
  cases={
   'repaired_output':'combined-output-on-recovery','isolation':'combined-output-on-recovery',
   'powered_output':'combined-output-off-recovery','receiving_word':'combined-output-off-recovery',
   'erased_mode':'combined-aps-on-recovery','repaired_aps':'combined-aps-off-recovery',
   'rearm':'combined-aps-on-recovery','missing_hold':'combined-aps-off-recovery',
   'lost_fuel':'combined-aps-on-recovery','clock_reset':'combined-aps-on-recovery',
   'false_stage':'combined-ces-cancel-feedback','repaired_fire':'combined-ces-fire-feedback',
   'missing_interval':'combined-ces-fire-feedback','false_final':'combined-output-on-recovery'}
  for kind,case in cases.items():
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights[case]);r=f['combined_trace'][740]
    if kind=='repaired_output':r['atca']['configuration']['output_faults']={}
    elif kind=='isolation':r['lm']['channel32']|=1
    elif kind=='powered_output':f['combined_trace'][420]['atca']['jet_words']=[2,0]
    elif kind=='receiving_word':r['feedback']['observed']^=0o4000
    elif kind=='erased_mode':r['atca']['configuration']['mode_fault']='none'
    elif kind=='repaired_aps':r['aps']['command_contacts']['faults']={}
    elif kind=='rearm':r['aps']['maintained_on']=True
    elif kind=='missing_hold':f['commands']=[e for e in f['commands'] if e.get('event')!='combined_original_hold_readback']
    elif kind=='lost_fuel':r['fuel_kg']+=10
    elif kind=='clock_reset':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='false_stage':r['stages']=1
    elif kind=='repaired_fire':r['ces']['configuration']['faults']={}
    elif kind=='missing_interval':f['combined_trace'].pop(300)
    elif kind=='false_final':f['final']['ascent_engine']['burned_kg']=0
    self.assertFalse(assess(f)['passed'],kind)
 def test_incomplete_flight_requests_fail_before_initialization(self):
  for kwargs in ({},{'duration':19,'return_pgns':True},{'duration':21,'return_pgns':True},{'return_pgns':True,'orbital':True},{'return_pgns':True,'recovery':lambda:None}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'Combined qualification'):execute(None,None,case='combined-output-on-recovery',**kwargs)
if __name__=='__main__':unittest.main()
