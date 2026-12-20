import math,unittest
from agc_rendezvous_target import assess,read

class TargetTests(unittest.TestCase):
 def target(self):
  mu=3.986032e14;r=6678166.
  return dict(tig_agc_s=100,intercept_agc_s=100+math.pi/2*math.sqrt(r**3/mu),
              initial_position_m=[r,0,0],required_velocity_m_s=[0,math.sqrt(mu/r),0],target_position_m=[0,r,0])
 def test_independent_consistency(self):
  r=assess(self.target(),3.986032e14)
  self.assertTrue(r['passed']);self.assertFalse(r['historical_validation']);self.assertFalse(r['flight_authorization'])
 def test_wrong_direction_rejected_without_mutation(self):
  t=self.target();t['required_velocity_m_s'][1]*=-1
  import copy
  before=copy.deepcopy(t)
  self.assertFalse(assess(t,3.986032e14)['passed']);self.assertEqual(t,before)
 def test_invalid_epochs_and_limits(self):
  t=self.target();t['intercept_agc_s']=t['tig_agc_s']
  with self.assertRaises(ValueError):assess(t,3.986032e14)
  with self.assertRaises(ValueError):assess(self.target(),3.986032e14,endpoint_limit_m=float('nan'))
 def test_read_is_banked_and_read_only(self):
  from agc_state_units import encode
  t=self.target();memory={};calls=[]
  for a,vals,scale in [(0o3412,[t['tig_agc_s']],2**28/100),(0o3655,[t['intercept_agc_s']],2**28/100),(0o3537,t['initial_position_m'],2**29),(0o3611,t['required_velocity_m_s'],12800),(0o3414,t['target_position_m'],2**29)]:
   for i,v in enumerate(vals):
    for j,w in enumerate(encode(v,scale)):memory[a+2*i+j]=w
  class Library:
   def cpu_memory(self,bank,offset):calls.append((bank,offset));return memory[bank*0o400+offset]
  class Computer:program='Artemis072';lib=Library()
  actual=read(Computer())
  self.assertEqual(len(calls),22);self.assertTrue(all(b==7 and 0<=a<0o400 for b,a in calls))
  self.assertTrue(assess(actual,3.986032e14)['passed'])
