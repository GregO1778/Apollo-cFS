import json,unittest
from evidence_encoding import value
class EvidenceEncodingTests(unittest.TestCase):
 def test_persisted_and_live_arrays_and_channel_keys_agree(self):
  live=dict(vector=(1.,2.,3.),channels={5:42,6:17});saved=json.loads(json.dumps(live))
  self.assertEqual(value(saved),value(live));self.assertIsInstance(live['vector'],tuple)
 def test_small_numeric_changes_and_added_fields_remain_visible(self):
  self.assertNotEqual(value({'x':1.}),value({'x':1.+1e-15}))
  self.assertNotEqual(value({'x':1}),value({'x':1,'new':0}))
 def test_key_collisions_and_invalid_numbers_fail(self):
  for x in ({1:'first','1':'second'},{True:0},float('nan'),float('inf'),{'nested':[float('-inf')]}):
   with self.subTest(x=x),self.assertRaises(ValueError):value(x)
if __name__=='__main__':unittest.main()
