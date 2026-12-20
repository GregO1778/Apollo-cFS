import unittest,json,gzip,copy
from pathlib import Path
from escape_recovery_evidence import assess
from escape_crew_margin import diagnose
class NominalRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  f=Path(__file__).parent/'fixtures';cls.failed=json.loads(gzip.decompress((f/'early-crew-drogue-impact-20261114.json.gz').read_bytes()));cls.good=json.loads(gzip.decompress((f/'crew-damping-native.json.gz').read_bytes()))['full']
 def test_contact_integrity_is_not_mission_success(self):
  self.assertTrue(assess(self.failed,require_contact=True)['passed']);self.assertFalse(assess(self.failed,require_nominal_recovery=True)['passed']);r=diagnose(self.failed);self.assertTrue(r['evidence_valid']);self.assertFalse(r['passed']);self.assertIsNotNone(r['qualified_s']);self.assertEqual(r['hold_shortfall_s'],0.)
 def test_complete_nominal_recovery_passes(self):self.assertTrue(assess(self.good,require_nominal_recovery=True)['passed'])
 def test_missing_main_events_rejected(self):
  for name in ['drogue_disconnect_pilot_deploy','main_line_stretch','main_second_reef','main_full_open']:
   with self.subTest(name=name):
    p=copy.deepcopy(self.good);p['escape']['recovery']['landing']['events']=[e for e in p['escape']['recovery']['landing']['events'] if e['name']!=name];self.assertFalse(assess(p,require_nominal_recovery=True)['passed'])
 def test_false_speed_does_not_hide_fast_contact(self):
  p=copy.deepcopy(self.failed);p['escape']['recovery']['landing']['impact']['downward_speed_m_s']=9.;r=assess(p,require_nominal_recovery=True);self.assertIn('Nominal three-main descent-speed bound exceeded',r['failures']);self.assertIn('Reported downward speed differs from physical contact state',r['failures'])
 def test_partial_area_rejected(self):
  p=copy.deepcopy(self.good);p['escape']['recovery']['landing']['drag_area_m2']*=.99;self.assertFalse(assess(p,require_nominal_recovery=True)['passed'])
 def test_late_inflation_rejected(self):
  p=copy.deepcopy(self.good);r=p['escape']['recovery'];r['landing']['configuration']['inflation_s']=1000.;r['configuration']['landing']['inflation_s']=1000.;self.assertIn('Main inflation unfinished at contact',assess(p,require_nominal_recovery=True)['failures'])
 def test_failed_canopies_rejected(self):
  p=copy.deepcopy(self.good);r=p['escape']['recovery'];r['landing']['configuration']['available_mains']=0;r['configuration']['landing']['available_mains']=0;self.assertFalse(assess(p,require_nominal_recovery=True)['passed'])
 def test_invalid_contact_position_fails_closed(self):
  for value in ([0.,0.,0.],[1e308,1e308,1e308]):
   with self.subTest(value=value):
    p=copy.deepcopy(self.good);cm=next(b for b in p['released_bodies'] if b['name']=='CM_ABORT');cm['position_m']=value;self.assertFalse(assess(p,require_nominal_recovery=True)['passed'])
if __name__=='__main__':unittest.main()

