import copy,json,unittest
from pathlib import Path
from unittest.mock import patch
from guidance_outage_clock import retained_offset
from ags_repeated_recovery import execute,CASES
from ags_outage_recovery_evidence import assess
class RetainedHistoryTests(unittest.TestCase):
 def entry(self,start,duration,end):return dict(seconds=end,acceptance=dict(passed=True),isolation=dict(isolated_at_s=start,events=[dict(event='guidance_supply_switch_on',seconds=start+duration)]))
 def test_cumulative_clock_offset(self):
  self.assertEqual(retained_offset([]),0)
  self.assertEqual(retained_offset([self.entry(1,3,100),self.entry(101,7.98,200)]),10.98)
 def test_invalid_history_rejected(self):
  for change in ('rejected','duplicate','overlap','nonfinite','offgrid','reversed'):
   h=[self.entry(1,3,100),self.entry(101,7.98,200)]
   if change=='rejected':h[0]['acceptance']['passed']=False
   if change=='duplicate':h[0]['isolation']['events']*=2
   if change=='overlap':h[1]['isolation']['isolated_at_s']=99
   if change=='nonfinite':h[0]['seconds']=float('nan')
   if change=='offgrid':h[0]['isolation']['events'][0]['seconds']+=.001
   if change=='reversed':h.reverse()
   with self.subTest(change=change),self.assertRaises(ValueError):retained_offset(h)
 def test_invalid_sequence_rejected_before_initialization(self):
  for outages in ((),(3,),(.02,60),(30,30),(True,3),(.03,3)):
   with self.subTest(outages=outages),patch('ags_repeated_recovery.RecoverySession',side_effect=AssertionError('must not initialize')),self.assertRaises(ValueError):execute(outages=outages)
class RepeatedFlightTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_repeated_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):del cls.flights
 def test_repeated_original_flights(self):
  self.assertEqual(set(self.flights),set(CASES))
  for name,f in self.flights.items():
   with self.subTest(name=name):
    self.assertTrue(f['passed']);self.assertEqual(len(f['recoveries']),2)
    first,second=f['recoveries'];self.assertEqual(first['final'],second['pre_outage'])
    for result in f['recoveries']:self.assertTrue(assess(result)['passed'],assess(result))
 def test_cumulative_clock_and_history_corruption_rejected(self):
  for mutation in ('latest_only','total','history','refill','clock_mapping'):
   f=copy.deepcopy(self.flights['mixed-repeat']['recoveries'][1])
   if mutation=='latest_only':f['proof']['ags_k_seconds']=f['outage_duration_s']
   if mutation=='total':f['cumulative_outage_s']+=.02
   if mutation=='history':f['final']['guidance_recovery_history'][0]['seconds']+=.02
   if mutation=='refill':f['final']['rcs']['fuel_kg']+=100
   if mutation=='clock_mapping':f['sequence_after']+=1
   with self.subTest(mutation=mutation):self.assertFalse(assess(f)['passed'])
