import copy,itertools,json,unittest
from pathlib import Path
from ags_multiaxis_evidence import assess,CASES
from ags_multiaxis_recovery import CASES as SCENARIOS
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from rcs_actuators import RcsActuators
from ags_powered_abort import execute

class CenteredAllocationTests(unittest.TestCase):
 def test_centered_multi_axis_rate_damping_preserves_force_balance(self):
  count=0
  for rate in itertools.product((-.07,0.,.07),repeat=3):
   c=estimate();c['translation_control']=True;a=AgsAtca(c)
   r=RcsActuators(rcs_configuration([6.3,0,0]))
   out=a.commands(.02,[0]*17,list(rate),r.jets,True,0o77777,0o37777)
   result=r.step(.02,*out,True,0o77777)
   self.assertLess(max(map(abs,result['force_body_n'])),1e-7,rate)
   if any(rate):self.assertTrue(any(out),rate)
   count+=1
  self.assertEqual(count,27)

class MultiaxisRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_multiaxis_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_eight_continuous_recovery_flights(self):
  self.assertEqual(CASES,SCENARIOS);self.assertEqual(set(self.flights),set(CASES))
  for name,f in self.flights.items():
   with self.subTest(case=name):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_recovery_evidence_rejected(self):
  for kind in ('reversal','center','isolation','power','hold','clock','fuel','impulse','authority','gap'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['multiaxis-nnn']);r=f['combined_trace'][950]
    if kind=='reversal':r['lm']['input31']^=1<<6
    elif kind=='center':f['combined_trace'][850]['rcs']['force_body_n'][0]=444.82
    elif kind=='isolation':f['combined_trace'][1130]['rcs']['jets'][0]['level']=1
    elif kind=='power':f['combined_trace'][1230]['atca']['configuration']['powered']=True
    elif kind=='hold':
     for e in f['commands']:
      if e.get('event')=='multiaxis_hold_readback':e['word']=1
    elif kind=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='fuel':r['rcs']['fuel_kg']-=.001
    elif kind=='impulse':r['rcs']['jets'][0]['impulse_n_s']+=1
    elif kind=='authority':r['lm']['channel30']^=0o1000
    elif kind=='gap':f['combined_trace'].pop(200)
    self.assertFalse(assess(f)['passed'],kind)
 def test_partial_runs_rejected(self):
  for kwargs in ({},{'duration':20,'return_pgns':True},{'duration':32,'return_pgns':False},{'duration':32,'return_pgns':True,'orbital':True}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'qualification'):execute(None,None,case='multiaxis-nnn',**kwargs)
