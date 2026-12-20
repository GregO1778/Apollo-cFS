import copy,gzip,json,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from cold_navigation_qualification import assess
from cold_recovery_evidence import assess as full_assess

class ColdNavigationTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.record=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/cold_recovery.json.gz').read_bytes()))
 def setUp(self):
  f=self.record;v=f['before_connect'];self.p=NS(guidance_quarantine=copy.deepcopy(v['guidance_quarantine']),elapsed=v['seconds']);self.proof=copy.deepcopy(f['proof'])
 def test_original_flight_and_independent_audit(self):
  self.assertTrue(assess(self.p,self.proof)['passed']);self.assertTrue(full_assess(self.record)['passed'],full_assess(self.record))
 def test_changed_cold_evidence_is_rejected(self):
  for kind in ('core','digest','active_loss','reference','sequence','star','angle','cdu','clock','epoch','transfer','missing','reticle','outage'):
   self.setUp();c=self.proof['cold_navigation'];a=c['alignment']
   if kind=='core':c['cores']['LM']['erased']['memory'][20]=1
   if kind=='digest':self.p.guidance_quarantine['cold_boot']['digest']='invalid'
   if kind=='active_loss':c['ags_core_lost']=1
   if kind=='reference':a['expected_reference'][0][0]+=.1
   if kind=='sequence':a['start_sequence']=0
   if kind=='star':a['marks'][0]['catalog'][0]+=.1
   if kind=='angle':a['marks'][0]['entered_degrees']+=1
   if kind=='cdu':a['marks'][0]['cdu'][0]+=20
   if kind=='clock':c['clock']['committed']=False
   if kind=='epoch':self.proof['lm']['pgns_initialization']['clock_words'][0]+=1
   if kind=='transfer':self.proof['transfer']['complete_at']=0
   if kind=='missing':del self.proof['cold_navigation']
   if kind=='reticle':a['marks'][1]['azimuth_degrees']+=1
   if kind=='outage':self.p.guidance_quarantine['isolated_at_s']+=.02
   with self.subTest(kind=kind):self.assertFalse(assess(self.p,self.proof)['passed'])
 def test_corrupted_continuity_and_control_are_rejected(self):
  for kind in ('jump','fuel','control','isolation'):
   f=copy.deepcopy(self.record)
   if kind=='jump':f['outage'][5]['position_m'][0]+=1
   if kind=='fuel':f['final']['rcs']['fuel_kg']+=10
   if kind=='control':f['control_steps'].pop(100)
   if kind=='isolation':f['outage'][0]['guidance_quarantine']['automatic_restart_permitted']=True
   with self.subTest(kind=kind):self.assertFalse(full_assess(f)['passed'])
