import copy,json,unittest
from pathlib import Path
from ags_atca_power_evidence import assess
class AtcaAuditTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.saved=json.loads((Path(__file__).parent/'fixtures/atca_power_audit.json').read_text())
 def test_saved_original_flight_accepted(self):self.assertTrue(assess(self.saved)['passed'],assess(self.saved))
 def reject(self,change):
  f=copy.deepcopy(self.saved);change(f);self.assertFalse(assess(f)['passed'])
 def test_stale_unpowered_jet_rejected(self):
  def change(f):next(x for x in f['trace'] if not x['vehicle']['ags_atca']['configuration']['powered'])['vehicle']['ags_atca']['jet_words']=[1,0]
  self.reject(change)
 def test_rcs_refill_rejected(self):self.reject(lambda f:f['trace'][1]['vehicle']['rcs'].__setitem__('fuel_kg',999999.))
 def test_clock_reset_rejected(self):self.reject(lambda f:f['clock_evidence']['computers']['AGS'].__setitem__('end_cycles',0))
 def test_guidance_power_loss_not_misclassified(self):self.reject(lambda f:f['trace'][0]['vehicle']['flight_services'].__setitem__('guidance_power_available',False))
 def test_missing_restoration_rejected(self):self.reject(lambda f:f.__setitem__('commands',[x for x in f['commands'] if x.get('event')!='restore_atca_power']))
if __name__=='__main__':unittest.main()
