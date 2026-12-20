import copy,json,unittest
from pathlib import Path
from ags_guidance_loss_evidence import assess
class GuidanceLossAuditTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.saved=json.loads((Path(__file__).parent/'fixtures/guidance_loss_audit.json').read_text())
 def test_actual_original_engine_coast_passes(self):self.assertTrue(assess(self.saved)['passed'],assess(self.saved))
 def reject(self,change):
  f=copy.deepcopy(self.saved);change(f);self.assertFalse(assess(f)['passed'])
 def test_computer_execution_during_outage_rejected(self):self.reject(lambda f:f['original_after']['LM'].__setitem__('cycles',0))
 def test_both_clock_records_forged_rejected(self):
  def change(f):
   for k in ('original_before','original_after'):f[k]['AGS']['cycles']=0
  self.reject(change)
 def test_fake_navigation_restoration_rejected(self):self.reject(lambda f:f['coast'][-1]['guidance_quarantine'].__setitem__('navigation_valid',True))
 def test_fabricated_coast_endpoint_rejected(self):
  def change(f):
   f['final']['position_m'][0]+=1.;f['coast'][-1]=copy.deepcopy(f['final'])
  self.reject(change)
 def test_sensor_delivery_during_outage_rejected(self):self.reject(lambda f:f.__setitem__('sensor_packets_delivered_during_coast',1))
 def test_missing_sample_rejected(self):self.reject(lambda f:f['coast'].pop(5))
 def test_intermediate_position_corruption_rejected(self):self.reject(lambda f:f['coast'][5]['position_m'].__setitem__(0,f['coast'][5]['position_m'][0]+1))
 def test_intermediate_velocity_corruption_rejected(self):self.reject(lambda f:f['coast'][5]['velocity_m_s'].__setitem__(0,f['coast'][5]['velocity_m_s'][0]+.01))
if __name__=='__main__':unittest.main()
