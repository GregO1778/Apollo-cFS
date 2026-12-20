import copy,itertools,json,unittest
from pathlib import Path
from ags_translation_evidence import assess,CASES
from ags_translation_recovery import CASES as SCENARIOS
from ags_powered_abort import execute
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from rcs_actuators import RcsActuators
class TranslationContactMatrix(unittest.TestCase):
 def test_256_contacts_power_and_authority_combinations(self):
  count=0
  for contacts in itertools.product((False,True),repeat=6):
   for powered,selected in itertools.product((False,True),repeat=2):
    c=estimate();c.update(powered=powered,translation_control=True);a=AgsAtca(c);r=RcsActuators(rcs_configuration([6.3,0,0]));word=0o37777
    for index,closed in enumerate(contacts):
     if closed:word &= ~(1<<(index+6))
    out=a.commands(.02,[0]*17,[0.,0.,0.],r.jets,selected,0o77777,word);f=r.step(.02,*out,True,0o77777)['force_body_n']
    for axis in range(3):
     direction=int(contacts[2*axis])-int(contacts[2*axis+1]) if powered and selected else 0
     if direction:self.assertGreaterEqual(direction*f[axis],889.64-1e-7)
     else:self.assertAlmostEqual(f[axis],0,places=7)
    count+=1
  self.assertEqual(count,256)
class TranslationRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_translation_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_twelve_original_translation_flights(self):
  self.assertEqual(CASES,SCENARIOS);self.assertEqual(set(self.flights),set(CASES))
  for case,f in self.flights.items():
   with self.subTest(case=case):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_translation_evidence_rejected(self):
  for kind in ('reversed_force','retained_force','live_outage','power_repaired','receiving_word','fuel_ledger','jet_geometry','impulse_ledger','main_restart','wrong_contact','hold_readback','clock_reset','missing_interval'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['translation-y-power-recovery']);r=f['combined_trace'][750]
    if kind=='reversed_force':r['rcs']['force_body_n'][1]*=-1
    elif kind=='retained_force':f['combined_trace'][830]['rcs']['force_body_n'][1]=889.64
    elif kind=='live_outage':f['combined_trace'][730]['atca']['jet_words']=[1,0]
    elif kind=='power_repaired':f['combined_trace'][730]['atca']['configuration']['powered']=True
    elif kind=='receiving_word':r['feedback']['observed']^=0o40000
    elif kind=='fuel_ledger':r['rcs']['fuel_kg']-=.001
    elif kind=='jet_geometry':r['rcs']['jets'][0]['direction_body']=[0,1,0]
    elif kind=='impulse_ledger':r['rcs']['jets'][0]['impulse_n_s']+=1
    elif kind=='main_restart':r['aps']['maintained_on']=True
    elif kind=='wrong_contact':r['lm']['input31']^=1<<8
    elif kind=='hold_readback':
     for e in f['commands']:
      if e.get('event')=='translation_hold_readback':e['word']=16384
    elif kind=='clock_reset':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='missing_interval':f['combined_trace'].pop(200)
    self.assertFalse(assess(f)['passed'],kind)
 def test_incomplete_requests_rejected(self):
  for kwargs in ({},{'duration':19,'return_pgns':True},{'duration':21,'return_pgns':True},{'return_pgns':True,'orbital':True}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'qualification'):execute(None,None,case='translation-x-positive',**kwargs)
if __name__=='__main__':unittest.main()
