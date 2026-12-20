import copy,math,unittest
from lm_powered_acceptance import assess_ascent,assess_descent
class FlightAcceptanceTests(unittest.TestCase):
 def test_cutoff_target_and_fuel_exhaustion_are_distinct(self):
  speed=1679.299;radial=5.9436
  row=dict(position=[1737400+18288,0,0],velocity=[radial,math.sqrt(speed**2-radial**2),0],fuel_kg=100,engine_force_n=0)
  result=dict(trace=[dict(engine_force_n=15568),row])
  self.assertTrue(assess_ascent(result)['passed'])
  row['fuel_kg']=0;self.assertFalse(assess_ascent(result)['passed'])
  row['fuel_kg']=100;row['velocity'][1]-=10;self.assertFalse(assess_ascent(result)['passed'])
 def test_no_cutoff_is_not_success(self):
  self.assertFalse(assess_ascent(dict(trace=[dict(engine_force_n=0)]))['passed'])
 def test_landing_requires_contact_and_original_program_completion(self):
  r=dict(landed=True,landing_confirmation=dict(display=dict(program='68',noun='43'),after_proceed=dict(verb='37')),vehicle=dict(velocity_m_s=[0,0,0],fuel_kg=10,engine_on=False,landing_gear=dict(last=dict(contacts=[dict(normal_force_n=100)]))),computer=dict(dsky=dict(program='00')))
  self.assertTrue(assess_descent(r)['passed'])
  missing=copy.deepcopy(r);missing.pop('landing_confirmation');self.assertFalse(assess_descent(missing)['passed'])
  r['computer']['dsky']['program']='66';self.assertFalse(assess_descent(r)['passed'])
  r['computer']['dsky']['program']='00';r['vehicle']['landing_gear']['last']['contacts']=[]
  self.assertFalse(assess_descent(r)['passed'])
if __name__=='__main__':unittest.main()
