import copy,gzip,json,unittest
from pathlib import Path
from escape_damping_evidence import assess
class CrewDampingEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/crew-damping-native.json.gz','rt',encoding='utf-8') as f:cls.saved=json.load(f)
 def test_complete_engineering_recovery_passes_without_historical_claim(self):
  r=assess(self.saved['full']);self.assertTrue(r['passed'],r);self.assertFalse(r['historical_aerodynamics_qualified'])
 def test_real_320_second_partial_is_not_a_completed_recovery(self):
  self.assertFalse(assess(self.saved['partial'])['passed']);self.assertTrue(assess(self.saved['partial'],require_contact=False)['passed'])
 def test_changed_qualification_limits_are_rejected(self):
  for key,value in [('maximum_angle_deg',6.),('maximum_rate_rad_s',.1),('hold_s',9.)]:
   p=copy.deepcopy(self.saved['full'])
   p['escape']['tower_jettison']['simulated_crew_qualification']['configuration'][key]=value
   p['escape']['configuration']['tower_jettison']['simulated_crew_qualification'][key]=value
   self.assertFalse(assess(p)['passed'])
 def test_changed_damping_formula_and_chronology_are_rejected(self):
  cases=[('dynamic_pressure_pa',-1.),('power_w',1.),('seconds',0.),('stiffness_nm_rad',[0.,0.,0.]),('coefficient_nm_s_rad',[0.,0.,0.]),('torque_body_nm',[0.,0.,0.]),('rate_rad_s',[0.,1.,0.])]
  for key,value in cases:
   with self.subTest(key=key):
    p=copy.deepcopy(self.saved['full']);p['escape']['canard']['whole_vehicle_damping'][key]=value;self.assertFalse(assess(p)['passed'])
  p=copy.deepcopy(self.saved['full']);p['escape']['configuration']['canard']['whole_vehicle_damping']['ratio']=1.;self.assertFalse(assess(p)['passed'])
 def test_forged_separation_body_velocity_is_rejected(self):
  p=copy.deepcopy(self.saved['full']);p['escape']['tower_jettison']['record']['retained']['velocity_m_s'][0]+=.01;self.assertFalse(assess(p)['passed'])
 def test_missing_model_or_contact_evidence_fails_closed(self):
  for key in ('canard','tower_jettison','recovery'):
   p=copy.deepcopy(self.saved['full']);del p['escape'][key];self.assertFalse(assess(p)['passed'])
if __name__=='__main__':unittest.main()
