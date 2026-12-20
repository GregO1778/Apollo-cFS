import copy,itertools,json,unittest
from pathlib import Path
from ags_rotation_evidence import assess,CASES
from ags_rotation_recovery import CASES as SCENARIOS
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from rcs_actuators import RcsActuators
from ags_powered_abort import execute

class RotationContactMatrix(unittest.TestCase):
 def test_768_contact_rate_power_authority_combinations(self):
  count=0
  for contacts in itertools.product((False,True),repeat=6):
   for gyro in (-.07,0.,.07):
    for powered,selected in itertools.product((False,True),repeat=2):
     c=estimate();c.update(powered=powered,translation_control=True);a=AgsAtca(c);r=RcsActuators(rcs_configuration([6.3,0,0]));word=0o37777
     for bit,closed in enumerate(contacts):
      if closed:word &= ~(1<<bit)
     expected=[.1*(int(contacts[p])-int(contacts[n]))-gyro for p,n in ((4,5),(0,1),(2,3))]
     out=a.commands(.02,[0]*17,[gyro]*3,r.jets,selected,0o77777,word);physical=r.step(.02,*out,True,0o77777)
     self.assertLess(max(map(abs,physical['force_body_n'])),1e-7)
     if powered and selected:
      for x,y in zip(a.demands,expected):self.assertAlmostEqual(x,y)
      if max(map(abs,expected))>.002:self.assertGreater(sum(t*d for t,d in zip(physical['torque_body_nm'],expected)),0)
     else:self.assertEqual(out,[0,0]);self.assertEqual(physical['torque_body_nm'],[0,0,0])
     count+=1
  self.assertEqual(count,768)

class RotationRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_rotation_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_all_27_continuous_rotation_combinations(self):
  self.assertEqual(CASES,SCENARIOS);self.assertEqual(set(self.flights),set(CASES));self.assertEqual(len(CASES),27)
  for name,f in self.flights.items():
   with self.subTest(case=name):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_rotation_and_recovery_evidence_rejected(self):
  for kind in ('reversal','rate','center','force','torque','mounting','isolation','power','hold','clock','fuel','impulse','authority','gap'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['rotation-nnn']);r=f['combined_trace'][950]
    if kind=='reversal':r['lm']['input31']^=1<<4
    elif kind=='rate':f['combined_trace'][790]['body_rate_rad_s'][0]=.1
    elif kind=='center':f['combined_trace'][850]['body_rate_rad_s'][0]=.1
    elif kind=='force':r['rcs']['force_body_n'][0]=444.82
    elif kind=='torque':r['rcs']['torque_body_nm'][0]+=1
    elif kind=='mounting':r['rcs']['jets'][0]['location_body_m'][0]+=1
    elif kind=='isolation':f['combined_trace'][1130]['rcs']['jets'][0]['level']=1
    elif kind=='power':f['combined_trace'][1230]['atca']['configuration']['powered']=True
    elif kind=='hold':
     for e in f['commands']:
      if e.get('event')=='rotation_hold_readback':e['word']=1
    elif kind=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='fuel':r['rcs']['fuel_kg']-=.001
    elif kind=='impulse':r['rcs']['jets'][0]['impulse_n_s']+=1
    elif kind=='authority':r['lm']['channel30']^=0o1000
    elif kind=='gap':f['combined_trace'].pop(200)
    self.assertFalse(assess(f)['passed'],kind)
 def test_partial_runs_rejected(self):
  for kwargs in ({},{'duration':20,'return_pgns':True},{'duration':32,'return_pgns':False},{'duration':32,'return_pgns':True,'orbital':True}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'qualification'):execute(None,None,case='rotation-nnn',**kwargs)
