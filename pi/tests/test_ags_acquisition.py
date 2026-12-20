import copy,gzip,json,math,unittest
from pathlib import Path
from ags_acquisition import configuration,check_range,MAX_RANGE_M,execute
from ags_acquisition_evidence import assess
from ags_qualified_initialization import Session

class AcquisitionTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.record=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/ags_acquisition.json.gz').read_bytes()))
 def test_stepwise_flight(self):
  a=assess(self.record);self.assertTrue(a['passed'],a);self.assertEqual(a['physical_steps'],4860);self.assertEqual(a['settled_steps'],1500)
 def test_source_range_rejection(self):
  for target in ([0,0,0],[MAX_RANGE_M,0,0],[MAX_RANGE_M+1,0,0],[math.nan,0,0],[math.inf,0,0]):
   with self.subTest(target=target),self.assertRaises(ValueError):check_range([0,0,0],target)
  self.assertAlmostEqual(check_range([0,0,0],[MAX_RANGE_M-1,0,0]),MAX_RANGE_M-1)
  with self.assertRaises(ValueError):configuration(0)
  with self.assertRaises(ValueError):configuration(math.pi)
 def test_corrupted_physical_and_control_evidence(self):
  for kind in ('step','clock','force','torque','fuel','jet','mode','selector','authority','output','inertia','rotation','translation','target','pointing','stage','handback'):
   f=copy.deepcopy(self.record);c=f['flight_continuation']['acquisition'];row=c['rows'][400]
   if kind=='step':c['rows'].pop(400)
   if kind=='clock':row['original_cycles']['AGS']+=1000
   if kind=='force':row['after']['force'][0]+=1
   if kind=='torque':row['after']['torque'][0]+=1
   if kind=='fuel':row['after']['rcs_fuel']+=1
   if kind=='jet':row['after']['jet_impulses'][0]+=1
   if kind=='mode':row['mode']=0
   if kind=='selector':row['selector']=16384
   if kind=='authority':row['input30']&=~0o1000
   if kind=='output':row['ports'][8]^=0o400000
   if kind=='inertia':row['after']['inertia'][0][0]+=1
   if kind=='rotation':row['after']['rate'][0]+=.1
   if kind=='translation':row['after']['velocity'][0]+=1
   if kind=='target':row['after']['csm'][0]+=1
   if kind=='pointing':c['pointing_deg']=0
   if kind=='stage':row['after']['stage_events']=[]
   if kind=='handback':c['rows'][-1]['input30']|=0o1000
   with self.subTest(kind=kind):self.assertFalse(assess(f)['passed'])
 def test_short_lived_original_transfer_and_final_store(self):
  s=Session();r=s.initialize(configuration(.03));self.assertTrue(r['passed'],r.get('checks'))
  a=r['initialization']['transfer_assessment'];self.assertEqual(a['received'],a['expected']);self.assertNotEqual(a['received'][-1],0)
  receipt=s.computers['AGS'].status()['navigation_receipt'];self.assertGreater(receipt['consumed_cycle'],receipt['received_cycle']);self.assertEqual(receipt['buffer'],a['received'])
  self.assertTrue(any(x.get('receipt_event')=='received' for x in r['initialization']['receiver_history']))
  s.computers['AGS'].lib.cpu_retained_reset();self.assertEqual(s.computers['AGS'].status()['navigation_receipt']['count'],0)

 def test_thrust_direction_and_selection_validation(self):
  f=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/ags_acquisition_thrust.json.gz').read_bytes()))
  result=assess(f);self.assertTrue(result['passed'],result);self.assertEqual(result['physical_steps'],5120)
  with self.assertRaises(ValueError):execute(selection='unknown')
 def test_corrupted_thrust_direction_evidence(self):
  original=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/ags_acquisition_thrust.json.gz').read_bytes()))
  for kind in ('reference','desired','selector','claimed-selection'):
   f=copy.deepcopy(original);c=f['flight_continuation']['acquisition']
   if kind=='reference':c['reference_words'][0]+=1
   if kind=='desired':c['rows'][700]['after']['desired']=[0,0,0]
   if kind=='selector':c['rows'][700]['selector']=0
   if kind=='claimed-selection':c['selection']='companion'
   with self.subTest(kind=kind):self.assertFalse(assess(f)['passed'])
