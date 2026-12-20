import hashlib,json,math,unittest
from v47_navigation import procedure
from v47_orbit_reference import assess
class OpticalFrameTests(unittest.TestCase):
 def test_default_procedure_retains_accepted_command_fingerprint(self):
  p=procedure();self.assertEqual(hashlib.sha256(json.dumps(p,sort_keys=True).encode()).hexdigest(),'1de6dc4cdfd1070e5166ac8f0db227c846065cd84a2d1bf3b9ac794094fa80bc')
  self.assertEqual(p,procedure(body_to_inertial=[1,0,0,0]))
 def test_rotated_optical_observations_change_keys_without_changing_timing_or_io_contract(self):
  a=procedure();b=procedure(body_to_inertial=[math.cos(.2),math.sin(.2),0,0])
  self.assertEqual(a['duration'],b['duration']);self.assertEqual(a['checks'],b['checks']);self.assertEqual(len(a['events']),len(b['events']))
  changes=[(x,y) for x,y in zip(a['events'],b['events']) if x!=y];self.assertTrue(changes)
  for x,y in changes:
   self.assertEqual({k:v for k,v in x.items() if k!='value'},{k:v for k,v in y.items() if k!='value'})
   self.assertEqual((x['computer'],x['action'],x['address']),('LM','input',0o15))
  self.assertFalse(assess(dict(procedure_sha256=hashlib.sha256(json.dumps(a,sort_keys=True).encode()).hexdigest()),body_to_inertial=[math.cos(.2),math.sin(.2),0,0])['passed'])
 def test_invalid_optical_orientation_is_rejected(self):
  for q in ([0,0,0,0],[1,0,0],[float('nan'),0,0,1]):
   with self.subTest(q=q),self.assertRaises(ValueError):procedure(body_to_inertial=q)
if __name__=='__main__':unittest.main()