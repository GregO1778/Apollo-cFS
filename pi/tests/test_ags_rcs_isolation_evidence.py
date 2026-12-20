import copy,json,unittest
from pathlib import Path
from ags_rcs_isolation_evidence import assess
class AuditTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_rcs_isolation.json').read_text())
 def test_actual_flights(self):
  for f in self.flights.values():self.assertTrue(assess(f)['passed'])
 def test_corrupted_physical_evidence_rejected(self):
  for corruption in ('mapping','impulse','contact','refill','clock','restore','missing'):
   with self.subTest(corruption=corruption):
    f=copy.deepcopy(self.flights['rcs-all-isolated']);row=f['rcs_contact_trace'][2]
    if corruption=='mapping':row['rcs']['jets'][0]['crew_disable_bit']=8
    if corruption=='impulse':row['rcs']['jets'][0]['impulse_n_s']+=1
    if corruption=='contact':row['input32']=0o77777
    if corruption=='refill':row['rcs']['fuel_kg']+=100
    if corruption=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']+=10000
    if corruption=='restore':f['commands']=[e for e in f['commands'] if e.get('event')!='crew_rcs_restore']
    if corruption=='missing':f['rcs_contact_trace'].pop()
    self.assertFalse(assess(f)['passed'])
if __name__=='__main__':unittest.main()
