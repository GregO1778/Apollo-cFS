import copy,json,unittest
from pathlib import Path
from escape_turnaround_evidence import assess
class TurnaroundAuditTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.saved=json.loads((Path(__file__).parent/'fixtures/escape_turnaround_audit.json').read_text())
 def test_physical_evidence_accepted(self):self.assertTrue(assess(self.saved)['passed'],assess(self.saved))
 def reject(self,change):
  p=copy.deepcopy(self.saved);change(p);self.assertFalse(assess(p)['passed'])
 def test_forged_rate_rejected(self):self.reject(lambda p:p['escape']['tower_jettison']['simulated_crew_qualification']['observations'][-1].__setitem__('body_rate_rad_s',[1.,0.,0.]))
 def test_missing_samples_rejected(self):self.reject(lambda p:p['escape']['tower_jettison']['simulated_crew_qualification']['observations'].pop(-2))
 def test_early_crew_command_rejected(self):self.reject(lambda p:p['escape']['tower_jettison']['events'][0].__setitem__('seconds',0.))
 def test_momentum_reset_rejected(self):self.reject(lambda p:p['escape']['tower_jettison']['record'].__setitem__('linear_momentum_after',[0.,0.,0.]))
 def test_unpowered_release_rejected(self):
  def change(p):
   for c in p['escape']['tower_jettison']['power']['channels'].values():c['fired_at']=None
  self.reject(change)
if __name__=='__main__':unittest.main()
