import unittest,copy,gzip,json
from pathlib import Path
from ags_surface_evidence import flight_evidence,review
class SurfaceFlightTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open((Path(__file__).parent/'fixtures').joinpath('surface-flight-fixture.json.gz'),'rt') as source:cls.fixture=json.load(source)
 def audit(self,f):
  errors=[];flight_evidence(f,lambda ok,msg:errors.append(msg) if not ok else None);return errors
 def test_original_modes_and_navigation_pass(self):self.assertEqual(self.audit(self.fixture),[])
 def test_altered_original_results_are_rejected(self):
  for fault in ('gyro','accel','initial','receipt','consumed','alignment','matrix','position','velocity','epoch'):
   with self.subTest(fault=fault):
    f=copy.deepcopy(self.fixture)
    if fault=='gyro':f['original']['gyro'][0]=0
    elif fault=='accel':f['original']['accel'][0]=1
    elif fault=='initial':f['initial']['passed']=False
    elif fault=='receipt':f['navigation']['transfer']['passed']=False
    elif fault=='consumed':f['navigation']['transfer']['data_consumed']=False
    elif fault in ('alignment','matrix'):
     r=[r for r in f['dense'] if r['phase']=='lunar-alignment' and r['original']['mode']==65536][-1]
     if fault=='alignment':r['original']['aligned']=0
     else:r['original']['matrix'][0]=0
    elif fault=='position':f['navigation']['transfer']['received'][0]+=100
    elif fault=='velocity':f['navigation']['transfer']['received'][4]+=100
    else:f['navigation']['clock']['seconds']+=10000
    self.assertTrue(self.audit(f))
 def test_component_fixture_cannot_qualify_full_flight(self):
  import tempfile,hashlib
  with gzip.open((Path(__file__).parent/'fixtures').joinpath('surface-step-fixture.json.gz'),'rt') as source:step=json.load(source)
  f=copy.deepcopy(self.fixture);f.update(configuration=step['configuration'],physical_start=step['initial'],dense=[],microsteps=0)
  with tempfile.TemporaryDirectory() as directory:
   path=Path(directory)/'empty.jsonl.gz'
   with gzip.open(path,'wt') as out:out.write('')
   f['micro_sha256']=hashlib.sha256(path.read_bytes()).hexdigest();r=review(f,path)
  self.assertFalse(r['passed']);self.assertIn('Original mode sequence differs',r['failures']);self.assertIn('Transferred epoch outside dense physical capture',r['failures'])
if __name__=='__main__':unittest.main()
