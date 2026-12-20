import copy,gzip,json,unittest
from pathlib import Path
from ags_attached_outage_evidence import assess
class AttachedOutageEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/ags_attached_outage.json.gz','rt') as f:cls.flight=json.load(f)
 @classmethod
 def tearDownClass(cls):del cls.flight
 def test_all_32_original_initialized_contact_and_supply_cases(self):
  self.assertEqual(len(self.flight['cases']),32);self.assertTrue(assess(self.flight)['passed'],assess(self.flight))
 def test_corrupted_clocks_trajectory_contacts_and_authority_are_rejected(self):
  for kind in ('clock','epoch','gap','duplicate','position','velocity','quarantine','engine','fuel','crew','rcs','reconnection','release_time','release_mass'):
   with self.subTest(kind=kind):
    d=copy.deepcopy(self.flight);c=d['cases'][0];row=c['trace'][5]
    if kind=='clock':c['computers_after']['LM']['cycles']=0
    elif kind=='epoch':d['attachment_epoch']=0
    elif kind=='gap':c['trace'].pop()
    elif kind=='duplicate':d['cases'][0]=copy.deepcopy(d['cases'][1])
    elif kind=='position':row['position_m'][0]=0
    elif kind=='velocity':row['velocity_m_s'][0]=100
    elif kind=='quarantine':row['guidance_quarantine']['navigation_valid']=True
    elif kind=='engine':row['engine_on']=True
    elif kind=='fuel':row['fuel_kg']=999999
    elif kind=='crew':row['guidance_quarantine']['last_crew_contacts']['channel30']=0
    elif kind=='rcs':row['rcs']['jets'][0]['level']=1
    elif kind=='reconnection':c['automatic_step_rejected']=False
    else:
     staged=next(v for v in d['cases'] if v['trace'][-1]['stage_events']);event=staged['trace'][3]['stage_events'][0]
     event['seconds' if kind=='release_time' else 'retained_mass_kg']+=1
    self.assertFalse(assess(d)['passed'],kind)
if __name__=='__main__':unittest.main()
