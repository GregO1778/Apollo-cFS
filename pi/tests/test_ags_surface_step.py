import unittest,copy,gzip,json
from pathlib import Path
from ags_surface_evidence import physical_step
class SurfaceStepTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open((Path(__file__).parent/'fixtures').joinpath('surface-step-fixture.json.gz'),'rt') as f:cls.fixture=json.load(f)
 def context(self):
  a=copy.deepcopy(self.fixture['initial']);totals={k:list(map(float,a[k])) for k in ('pipa','asa','gyro')};metrics={k:0. for k in ('max_contact_force_error','max_position_error','max_velocity_error','max_rotation_error','max_pulse_error')};return a,totals,metrics
 def test_captured_physical_steps_pass_independent_audit(self):
  a,totals,metrics=self.context();errors=[]
  for count,row in enumerate(self.fixture['rows']):a=physical_step(a,row,self.fixture['configuration'],totals,metrics,count,lambda ok,msg:errors.append(msg) if not ok else None)
  self.assertEqual(errors,[])
 def test_corrupted_contact_dynamics_clock_and_pulses_are_rejected(self):
  changes=[('contact.force_body_n.0',1),('contact.normal',1),('physical.position.0',.01),('physical.velocity.0',.001),('physical.attitude.1',.001),('physical.rate.0',.001),('physical.mass',.1),('physical.seconds',.001),('physical.pipa.0',2),('physical.asa.0',2),('physical.gyro.0',2),('index',1),('gyro_bias.0',.02)]
  for path,delta in changes:
   with self.subTest(path=path):
    row=copy.deepcopy(self.fixture['rows'][0]);a,totals,metrics=self.context();errors=[]
    if path=='contact.normal':row['contact']['contacts'][0]['normal_force_n']+=delta
    else:
     parts=path.split('.');obj=row
     for part in parts[:-1]:obj=obj[int(part) if isinstance(obj,list) else part]
     key=int(parts[-1]) if isinstance(obj,list) else parts[-1];obj[key]+=delta
    physical_step(a,row,self.fixture['configuration'],totals,metrics,0,lambda ok,msg:errors.append(msg) if not ok else None);self.assertTrue(errors)
 def test_missing_foot_is_rejected(self):
  row=copy.deepcopy(self.fixture['rows'][0]);row['contact']['contacts'].pop();a,totals,metrics=self.context();errors=[];physical_step(a,row,self.fixture['configuration'],totals,metrics,0,lambda ok,msg:errors.append(msg) if not ok else None);self.assertIn('Four-foot contact record incomplete',errors)
if __name__=='__main__':unittest.main()