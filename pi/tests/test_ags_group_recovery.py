import copy,json,unittest
from pathlib import Path
from ags_group_recovery import CASES as SCENARIOS
from ags_group_evidence import CASES,assess
from ags_powered_abort import execute
class GroupRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_group_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_all_sixteen_group_phase_flights(self):
  self.assertEqual(len(CASES),16);self.assertEqual({v[5] for v in CASES.values()},{0,1});self.assertEqual(CASES,SCENARIOS);self.assertEqual(set(self.flights),set(CASES));self.assertEqual({v[4] for v in CASES.values()},set(range(1,9)))
  for name,f in self.flights.items():
   with self.subTest(case=name):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_group_recovery_is_rejected(self):
  for kind in ('disabled_firing','wrong_mapping','contact_flag','unrelated_contact','force','torque','rate','fuel','clock','gap'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['group-recovery-1-p0']);row=f['combined_trace'][1130];jet=next(j for j in row['rcs']['jets'] if j['crew_disable_bit']==1)
    if kind=='disabled_firing':jet['level']=1;jet['commanded']=True
    elif kind=='wrong_mapping':jet['crew_disable_bit']=2
    elif kind=='contact_flag':jet['crew_disabled']=False
    elif kind=='unrelated_contact':row['lm']['channel32']^=1<<9
    elif kind=='force':row['rcs']['force_body_n'][1]=100
    elif kind=='torque':row['rcs']['torque_body_nm'][0]+=1
    elif kind=='rate':f['combined_trace'][1195]['body_rate_rad_s'][0]=-.1
    elif kind=='fuel':row['rcs']['fuel_kg']+=1
    elif kind=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='gap':f['combined_trace'].pop(1119)
    self.assertFalse(assess(f)['passed'],kind)
 def test_partial_qualification_requests_are_rejected(self):
  for kwargs in ({},{'duration':20,'return_pgns':True},{'duration':32,'return_pgns':False},{'duration':32,'return_pgns':True,'orbital':True}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'qualification'):execute(None,None,case='group-recovery-1-p0',**kwargs)
