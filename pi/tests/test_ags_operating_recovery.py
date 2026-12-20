import copy,json,unittest
from pathlib import Path
from ags_operating_evidence import assess,CASES
from ags_operating_recovery import CASES as SCENARIOS
from ags_powered_abort import execute
class OperatingRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_operating_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_eight_original_operating_cases(self):
  self.assertEqual(CASES,SCENARIOS);self.assertEqual(set(self.flights),set(CASES))
  for case,f in self.flights.items():
   with self.subTest(case=case):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_operating_evidence_rejected(self):
  for kind in ('wrong_rate','undamped','live_outage','power_repaired','receiving_word','hidden_mode','main_restart','early_handoff','hold_readback','fuel_refill','clock_reset','missing_interval'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['operating-manual-power-recovery']);r=f['combined_trace'][730]
    if kind in ('wrong_rate','undamped'):
     low,high=(15.8,16.00001) if kind=='wrong_rate' else (16.8,17.00001)
     for row in f['combined_trace']:
      if low<row['seconds']<high:row['body_rate_rad_s'][1]=-.1 if kind=='wrong_rate' else .1
     for row in f['trace']:
      if low<row['seconds']<high:row['vehicle']['body_rate_rad_s'][1]=-.1 if kind=='wrong_rate' else .1
    elif kind=='live_outage':r['atca']['jet_words']=[1,0]
    elif kind=='power_repaired':r['atca']['configuration']['powered']=True
    elif kind=='receiving_word':r['feedback']['observed']^=0o40000
    elif kind=='hidden_mode':r['atca']['configuration']['mode_control']='auto'
    elif kind=='main_restart':r['aps']['maintained_on']=True
    elif kind=='early_handoff':r['lm']['channel30']&=~0o1000
    elif kind=='hold_readback':
     for e in f['commands']:
      if e.get('event')=='operating_original_hold_readback':e['word']=16384
    elif kind=='fuel_refill':r['fuel_kg']+=10
    elif kind=='clock_reset':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='missing_interval':f['combined_trace'].pop(200)
    self.assertFalse(assess(f)['passed'],kind)
 def test_incomplete_operating_requests_rejected(self):
  for kwargs in ({},{'duration':19,'return_pgns':True},{'duration':21,'return_pgns':True},{'return_pgns':True,'orbital':True}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'qualification'):execute(None,None,case='operating-roll-positive',**kwargs)
if __name__=='__main__':unittest.main()
