import unittest,copy
from physical_substeps import advance
class Plant:
 def __init__(self):self.elapsed=0.;self.calls=[]
 def step(self,dt,discretes,lm):
  # Replicate the physical model's transactional copy/commit.
  candidate=copy.deepcopy(self);candidate.elapsed+=dt;candidate.calls.append((dt,discretes,lm));self.__dict__.update(candidate.__dict__)
  n=len(self.calls);return dict(pipa=[n,-n,0],asa=[1,2,3],asa_gyro=[4,5,6],engine_on=n==10)
class SubstepTests(unittest.TestCase):
 def test_conserves_all_pulses_and_final_discretes_without_bound_override(self):
  p=Plant();rows=[];s=advance(p,.02,7,{'x':1},parts=10,observe=lambda i,t,p,s:rows.append((i,t,p.elapsed)))
  self.assertEqual(s,dict(pipa=[55,-55,0],asa=[10,20,30],asa_gyro=[40,50,60],engine_on=True));self.assertAlmostEqual(p.elapsed,.02);self.assertEqual(len(rows),10);self.assertNotIn('step',p.__dict__)
  advance(p,.02,7,{'x':1});self.assertAlmostEqual(p.elapsed,.04)
 def test_invalid_request_never_advances(self):
  for kw in ({'parts':True},{'parts':3},{'parts':0},{'parts':100},{'observe':1}):
   p=Plant()
   with self.assertRaises(ValueError):advance(p,.02,0,{},**kw)
   self.assertEqual(p.elapsed,0)
 def test_clock_discontinuity_rejected(self):
  class Broken(Plant):
   def step(self,*args):return dict(pipa=[0]*3,asa=[0]*3,asa_gyro=[0]*3)
  with self.assertRaisesRegex(ValueError,'clock discontinuity'):advance(Broken(),.02,0,{})
 def test_actual_vehicle_matches_explicit_substeps(self):
  from lunar_environment import LunarEnvironment
  c={'body_rate_rad_s':[.001,-.002,.003],'asa_gyro_calibration':{}}
  a=LunarEnvironment(c);b=LunarEnvironment(c)
  for _ in range(100):
   signal=advance(a,.02,0o777777,None,parts=10);totals={k:[0,0,0] for k in ('pipa','asa','asa_gyro')}
   for _ in range(10):
    step=b.step(.002,0o777777)
    for k in totals:totals[k]=[x+y for x,y in zip(totals[k],step[k])]
   self.assertTrue(all(signal[k]==v for k,v in totals.items()));self.assertEqual(a.snapshot(),b.snapshot())
 def test_invalid_time_never_advances(self):
  for dt in (0,-.02,.03,float('nan'),float('inf'),True):
   p=Plant()
   with self.assertRaises(ValueError):advance(p,dt,0,{})
   self.assertEqual(p.elapsed,0)
if __name__=='__main__':unittest.main()
