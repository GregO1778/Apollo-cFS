import copy,json,unittest
from pathlib import Path
from saturn_cmc_handoff_evidence import assess
class ConnectedCmcEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.record=json.loads((Path(__file__).resolve().parents[1]/'validation/package2-20261106/connected-cmc-native-v1.json').read_text())
 def test_original_connected_execution_has_independent_physical_response(self):self.assertTrue(assess(self.record)['passed'])
 def test_reported_success_cannot_hide_missing_physical_response(self):
  r=copy.deepcopy(self.record);r['controlled']['body']['body_rate_rad_s']=r['before']['body']['body_rate_rad_s'][:]
  self.assertFalse(assess(r)['passed'])
 def test_missing_enable_or_changed_control_contact_is_rejected(self):
  r=copy.deepcopy(self.record);r['events']=[e for e in r['events'] if e['address']!=0o31]
  self.assertFalse(assess(r)['passed'])
  r=copy.deepcopy(self.record)
  for x in r['feedback']:
   if x.get('source')=='CMC control DIN9':x['bit']=9
  self.assertFalse(assess(r)['passed'])
 def test_zero_fuel_use_or_clock_reset_is_rejected(self):
  r=copy.deepcopy(self.record);r['controlled']['propulsion']['ullage']['consumed_mass_kg']=r['before']['propulsion']['ullage']['consumed_mass_kg']
  self.assertFalse(assess(r)['passed'])
  r=copy.deepcopy(self.record);r['controlled']['seconds']=0
  self.assertFalse(assess(r)['passed'])
if __name__=='__main__':unittest.main()
