import copy,json,unittest
from pathlib import Path
from atca_output_evidence import assess
class EvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/atca_output_flights.json').read_text())
 def test_original_flights(self):
  for f in self.flights.values():self.assertTrue(assess(f)['passed'])
 def test_corruptions_rejected(self):
  for what in ('fault','output','impulse','restore','clock','fuel','authority','missing'):
   with self.subTest(what=what):
    f=copy.deepcopy(self.flights['rcs-output-on']);row=f['rcs_contact_trace'][400]
    if what=='fault':row['atca']['configuration']['output_faults']={}
    if what=='output':row['atca']['jet_words'][0]^=2
    if what=='impulse':row['rcs']['jets'][1]['impulse_n_s']+=1
    if what=='restore':next(e for e in f['commands'] if e.get('event')=='crew_rcs_restore')['seconds']=8.4
    if what=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']+=10000
    if what=='fuel':row['rcs']['fuel_kg']+=100
    if what=='authority':row['input30']&=~0o1000
    if what=='missing':f['rcs_contact_trace'].pop()
    self.assertFalse(assess(f)['passed'])
if __name__=='__main__':unittest.main()
