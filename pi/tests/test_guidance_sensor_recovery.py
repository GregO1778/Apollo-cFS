import copy,json,unittest
from pathlib import Path
from unittest.mock import patch
from guidance_sensor_recovery import Delivery,GROUPS,qualified
from ags_physical_recovery import execute
from ags_sensor_recovery_evidence import assess
class DeliveryTests(unittest.TestCase):
 def test_exact_fifty_sample_boundary(self):
  d=Delivery()
  for n in range(1,51):
   d.observe(n/50,dict.fromkeys(GROUPS,True));self.assertEqual(qualified(d.snapshot(),n/50),n>=50)
 def test_each_path_resets_independently(self):
  for group in GROUPS:
   d=Delivery()
   for n in range(1,51):d.observe(n/50,dict.fromkeys(GROUPS,True))
   d.observe(1.02,{k:k!=group for k in GROUPS});self.assertFalse(qualified(d.snapshot(),1.02));self.assertEqual(d.streams[group]['samples'],0)
   for k in GROUPS:
    if k!=group:self.assertEqual(d.streams[k]['samples'],51)
   for n in range(1,51):d.observe(1.02+n/50,dict.fromkeys(GROUPS,True));self.assertEqual(qualified(d.snapshot(),1.02+n/50),n==50)
 def test_invalid_observations_are_atomic(self):
  for time,flags in ((float('nan'),dict.fromkeys(GROUPS,True)),(.02,{}),(.02,dict.fromkeys(GROUPS,1)),(.04,dict.fromkeys(GROUPS,True))):
   d=Delivery();d.observe(0,dict.fromkeys(GROUPS,True));before=copy.deepcopy(d.__dict__)
   with self.subTest(time=time,flags=flags),self.assertRaises(ValueError):d.observe(time,flags)
   self.assertEqual(before,d.__dict__)
 def test_missing_stale_or_invalid_proof_rejected(self):
  good={k:dict(samples=50,last_seconds=1.) for k in GROUPS}
  for bad in (None,{},dict(good,extra={})) :self.assertFalse(qualified(bad,1.))
  for field,value in (('samples',True),('samples',49),('samples',float('inf')),('last_seconds',.98),('last_seconds',float('nan')),('last_seconds',None)):
   bad=copy.deepcopy(good);bad['asa'][field]=value;self.assertFalse(qualified(bad,1.))
class SensorRecoveryFlights(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_sensor_recovery.json').read_text())
 @classmethod
 def tearDownClass(cls):del cls.flights
 def test_all_original_sensor_fault_recoveries(self):
  self.assertEqual(set(self.flights),{'nominal',*GROUPS})
  for name,f in self.flights.items():
   with self.subTest(name=name):self.assertTrue(f['passed']);self.assertTrue(assess(f)['passed'],assess(f))
 def test_evidence_corruptions_rejected(self):
  for kind in ('receipt','streak','gap','missing','accepted','changed','early'):
   f=copy.deepcopy(self.flights['pipa'])
   if kind=='receipt':next(r for r in f['sensor_delivery_receipts'] if not r['delivered']['pipa'])['delivered']['pipa']=True
   if kind=='streak':f['proof']['sensor_delivery']['pipa']['samples']=49
   if kind=='gap':f['sensor_delivery_receipts'].pop(10)
   if kind=='missing':f['blocked_reconnections'].pop()
   if kind=='accepted':f['blocked_reconnections'][0]['rejected']=False
   if kind=='changed':f['blocked_reconnections'][0]['unchanged']=False
   if kind=='early':f['blocked_reconnections'][1]['proof']['sensor_delivery']['pipa']['samples']=50
   with self.subTest(kind=kind):self.assertFalse(assess(f)['passed'])
 def test_invalid_fault_rejected_before_initialization(self):
  with patch('ags_physical_recovery.RecoverySession',side_effect=AssertionError('must not initialize')),self.assertRaises(ValueError):execute(sensor_interruption='unknown')
