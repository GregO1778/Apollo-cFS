import copy,gzip,json,unittest,gc
from pathlib import Path
from ags_body_alignment_evidence import assess,assess_body
class BodyAlignmentTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/ags_body_alignment_segment.json.gz','rt') as f:cls.flight=json.load(f)
 @classmethod
 def tearDownClass(cls):del cls.flight;gc.collect()
 def test_body_segment_and_fresh_navigation(self):self.assertEqual(assess_body(self.flight),{'passed':True,'failures':[]})
 def test_partial_component_fixture_cannot_qualify_whole_flight(self):self.assertFalse(assess(self.flight)['passed'])
 def test_altered_segment_is_rejected(self):
  root=('flight_continuation',);g=root+('body_alignment',);ret=root+('return_control',)
  cases=[('reset before',g+('before','position',0),0),('lost dwell',g+('rows',),[]),('wrong body matrix',g+('rows',400,'original','matrix_words',0),0),('engine contact',g+('rows',400,'original','ports',16),0o777777),('unsafe authority',g+('rows',400,'input30'),0),('released isolation',g+('rows',400,'input32'),0o77777),('physical force',g+('rows',400,'after','force',0),1),('clock',g+('rows',400,'original_cycles','AGS'),0),('compensation',g+('rows',400,'original','gyro_words',0),0),('bypassed navigation',g+('guard','rejected'),False),('stale return',ret+('control_handoff','proof','load_epoch'),-99999),('changed preceding endpoint',root+('prefix','return_control','control_handoff','after','position',0),0)]
  for name,path,value in cases:
   with self.subTest(name=name):
    f=copy.deepcopy(self.flight);target=f
    for key in path[:-1]:target=target[key]
    target[path[-1]]=value;self.assertFalse(assess_body(f)['passed'],name)
if __name__=='__main__':unittest.main()
