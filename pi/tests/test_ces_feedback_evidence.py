import copy,json,unittest
from pathlib import Path
from ces_feedback_evidence import assess
class EvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ces_feedback_flights.json').read_text())
 def test_actual_original_flights(self):
  for f in self.flights.values():self.assertTrue(assess(f)['passed'])
 def test_corrupted_evidence_rejected(self):
  for kind in ('fault','readback','unowned','physical','cutoff','clock','fuel','missing'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['ces-feedback-on']);row=f['feedback_trace'][389]
    if kind=='fault':row['faults']=None
    if kind=='readback':row['observed']^=0o4000
    if kind=='unowned':row['delivered']^=1
    if kind=='physical':row['physical_engine_on']=not row['physical_engine_on']
    if kind=='cutoff':f['final']['engine_on']=True
    if kind=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']+=10000
    if kind=='fuel':f['trace'][40]['vehicle']['fuel_kg']+=1000
    if kind=='missing':f['feedback_trace'].pop()
    self.assertFalse(assess(f)['passed'])
if __name__=='__main__':unittest.main()
