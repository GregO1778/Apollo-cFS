import copy,json,unittest
from pathlib import Path
from unittest.mock import patch
from guidance_outage_clock import plan
from ags_physical_recovery import execute
from ags_outage_recovery_evidence import assess,CASES
class OutageClockTests(unittest.TestCase):
 def test_original_clock_entry_units_and_boundaries(self):
  for seconds,cs,word in ((.02,2,'+00002'),(.18,18,'+00018'),(.2,20,'+00020'),(1.02,102,'+00102'),(3,300,'+00300'),(7.98,798,'+00798'),(59.98,5998,'+05998')):
   with self.subTest(seconds=seconds):
    p=plan(seconds);self.assertEqual(p['centiseconds'],cs);self.assertEqual(p['registers'],['+00000','+00000',word]);self.assertEqual(p['keys'],'V25E+00000E+00000E'+word+'E');self.assertEqual(p['seconds'],seconds)
 def test_invalid_outage_is_rejected_before_computer_initialization(self):
  for seconds in (True,None,'3',float('nan'),float('inf'),-1,0,.01,.03,60,1e100):
   with self.subTest(seconds=seconds),patch('ags_physical_recovery.RecoverySession',side_effect=AssertionError('must not initialize')):
    with self.assertRaises(ValueError):execute(outage_seconds=seconds)
class OutageRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_outage_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):del cls.flights
 def test_all_seven_retained_physical_recoveries(self):
  self.assertEqual(set(self.flights),set(CASES))
  for name,f in self.flights.items():
   with self.subTest(case=name):self.assertTrue(f['passed']);self.assertEqual(f['outage_duration_s'],CASES[name]);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_clock_and_recovery_evidence_rejected(self):
  for kind in ('duration','k_seconds','k_display','v73_request','clock_word','unrelated_epoch','supply_time','alignment','frozen_cpu','physical_epoch','missing_outage'):
   with self.subTest(kind=kind):
    f=copy.deepcopy(self.flights['outage-102'])
    if kind=='duration':f['outage_duration_s']+=.02
    elif kind=='k_seconds':f['proof']['ags_k_seconds']=3.
    elif kind=='k_display':f['proof']['k_display']['registers'][2]='+00300'
    elif kind=='v73_request':f['clock']['requested_centiseconds']=300
    elif kind=='clock_word':f['clock']['after']['words']['clock'][1]^=1
    elif kind=='unrelated_epoch':f['clock']['after']['words']['tephem'][2]^=1
    elif kind=='supply_time':next(e for e in f['before_connect']['guidance_quarantine']['events'] if e['event']=='guidance_supply_switch_on')['seconds']+=.02
    elif kind=='alignment':f['alignment']['duration_seconds']=0
    elif kind=='frozen_cpu':f['original_after_outage_cycles']['AGS']+=1
    elif kind=='physical_epoch':f['physical_load']['seconds']+=.02
    elif kind=='missing_outage':f['outage'].pop()
    self.assertFalse(assess(f)['passed'],kind)
 def test_unbounded_declared_outage_rejected_before_integration(self):
  for duration in (True,float('nan'),float('inf'),1e100,-1,0,60):
   f=copy.deepcopy(self.flights['outage-102']);f['outage_duration_s']=duration
   with self.subTest(duration=duration),patch('ags_physical_recovery_evidence.coast',side_effect=AssertionError('must not integrate')):self.assertFalse(assess(f)['passed'])
