import copy,gzip,json,math,unittest
from pathlib import Path
from escape_recovery_evidence import assess,linear_conservation
class MissionEscapeEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/escape-mission-timed.json.gz','rt') as f:cls.plant=json.load(f)
 def record(self,p):return next(x for x in p['releases'] if x['name']=='CM_ESCAPE')['mechanics']
 def test_actual_one_ulp_mission_separation_and_contact_pass(self):
  rec=self.record(self.plant);a=rec['linear_momentum_before'][2];b=rec['linear_momentum_after'][2]
  self.assertEqual(abs(a-b),math.ulp(a));self.assertGreater(math.ulp(a),1e-7)
  result=assess(self.plant,require_contact=True);self.assertTrue(result['passed'],result)
  self.assertFalse(result['historical_abort_validated'])
 def test_changed_body_velocity_is_not_hidden_by_matching_ledgers(self):
  p=copy.deepcopy(self.plant);r=self.record(p);r['released']['velocity_m_s'][2]+=.001
  self.assertFalse(assess(p,require_contact=True)['passed'])
 def test_real_impulse_errors_above_numerical_floor_fail(self):
  for delta in (.00001,.001,1.):
   with self.subTest(delta=delta):
    p=copy.deepcopy(self.plant);self.record(p)['linear_momentum_after'][2]+=delta
    self.assertFalse(assess(p,require_contact=True)['passed'])
 def test_bench_absolute_bound_is_not_replaced_by_broad_relative_tolerance(self):
  r=dict(linear_momentum_before=[1.,0.,0.],linear_momentum_after=[1.+2e-7,0.,0.],retained=dict(mass_kg=.5,velocity_m_s=[1.,0.,0.]),released=dict(mass_kg=.5,velocity_m_s=[1.,0.,0.]))
  self.assertFalse(linear_conservation(r))
 def test_forging_both_ledgers_still_fails(self):
  p=copy.deepcopy(self.plant);r=self.record(p)
  for k in ('linear_momentum_before','linear_momentum_after'):r[k][2]+=1.
  self.assertFalse(assess(p,require_contact=True)['passed'])
if __name__=='__main__':unittest.main()
