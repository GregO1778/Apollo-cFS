import copy,itertools,json,unittest
from pathlib import Path
from ags_coupled_evidence import assess,CASES
from ags_coupled_recovery import CASES as SCENARIOS
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from rcs_actuators import RcsActuators
from ags_powered_abort import execute
class CoupledComponentTests(unittest.TestCase):
 def test_3888_rate_contact_power_authority_combinations(self):
  count=0
  for ra,rs,ta,ts in itertools.product(range(3),(-1,1),range(3),(-1,1)):
   for rate in itertools.product((-.07,0.,.07),repeat=3):
    for powered,selected in itertools.product((False,True),repeat=2):
     c=estimate();c.update(powered=powered,translation_control=True);a=AgsAtca(c);r=RcsActuators(rcs_configuration([6.3,0,0]));word=0o37777
     word&=~(1<<(((5,6),(1,2),(3,4))[ra][rs<0]-1));word&=~(1<<(((7,8),(9,10),(11,12))[ta][ts<0]-1))
     out=a.commands(.02,[0]*17,list(rate),r.jets,selected,0o77777,word);v=r.step(.02,*out,True,0o77777)
     if powered and selected:
      self.assertGreaterEqual(ts*v['force_body_n'][ta],889.64-1e-7)
      baseline=[0.,-ts*134.869424 if ta==2 else 0.,ts*134.869424 if ta==1 else 0.]
      for k,limit in enumerate((1389.706644,1493.6521816,1493.6521816)):self.assertLessEqual(abs(v['torque_body_nm'][k]-baseline[k]),limit+1e-7)
      self.assertTrue(all(abs(v['force_body_n'][k])<1e-7 for k in range(3) if k!=ta),(ra,rs,ta,ts,rate,v))
     else:self.assertEqual(out,[0,0]);self.assertEqual(v['force_body_n'],[0,0,0])
     count+=1
  self.assertEqual(count,3888)
 def test_pitch_authority_survives_competing_yaw_correction(self):
  c=estimate();c['translation_control']=True;a=AgsAtca(c);r=RcsActuators(rcs_configuration([6.3,0,0]))
  word=0o37777 & ~(1<<1) & ~(1<<7)
  out=a.commands(.02,[0]*17,[.001,-.0087,-.0087],r.jets,True,0o77777,word)
  v=r.step(.02,*out,True,0o77777)
  self.assertLess(v['torque_body_nm'][1],-1000)
  self.assertLessEqual(v['force_body_n'][0],-889.64+1e-7)
  self.assertEqual(v['force_body_n'][1:],[0,0])
class CoupledRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_coupled_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):
  # Release large flight histories when this test class has finished.
  del cls.flights
 def test_36_continuous_coupled_flights(self):
  self.assertEqual(CASES,SCENARIOS);self.assertEqual(set(self.flights),set(CASES));self.assertEqual(len(CASES),36)
  for name,f in self.flights.items():
   with self.subTest(case=name):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_invalid_coupling_evidence_rejected(self):
  for kind in ('unrequested_force','missing_force','rate','contact','torque','power','isolation','fuel','clock','gap'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['coupled-r0-1-t1-1']);r=f['combined_trace'][790]
    if kind=='unrequested_force':r['rcs']['force_body_n'][0]=444.82
    elif kind=='missing_force':r['rcs']['force_body_n'][1]=0
    elif kind=='rate':r['body_rate_rad_s'][0]=.1
    elif kind=='contact':r['lm']['input31']^=1<<6
    elif kind=='torque':r['rcs']['torque_body_nm'][0]+=1
    elif kind=='power':f['combined_trace'][1230]['atca']['configuration']['powered']=True
    elif kind=='isolation':f['combined_trace'][1130]['rcs']['jets'][0]['level']=1
    elif kind=='fuel':r['rcs']['fuel_kg']-=.001
    elif kind=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    elif kind=='gap':f['combined_trace'].pop(200)
    self.assertFalse(assess(f)['passed'],kind)
 def test_partial_requests_rejected(self):
  for kwargs in ({},{'duration':20,'return_pgns':True},{'duration':32,'return_pgns':False},{'duration':32,'return_pgns':True,'orbital':True}):
   with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'qualification'):execute(None,None,case='coupled-r0-1-t1-1',**kwargs)
