import copy,gzip,json,unittest
from pathlib import Path
from ags_calibrated_handoff_evidence import assess
from ags_calibrated_handoff import execute
from cold_physical_recovery import execute as recovery

class CalibratedHandoffTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flight=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/ags_calibrated_handoff.json.gz').read_bytes()))
 @classmethod
 def tearDownClass(cls):del cls.flight
 def test_continuous_calibration_navigation_and_control(self):
  result=assess(self.flight);self.assertTrue(result['passed'],result)
 def test_invalid_inputs_before_initialization(self):
  with self.assertRaises(ValueError):execute(case='unknown')
  for value in (True,1,'yes'):
   with self.assertRaises(ValueError):recovery(continuation_navigation=value)
 def test_corrupt_handoff_rejected(self):
  changes=[lambda c:c['navigation_refresh'].__setitem__('receiver_history',[]),lambda c:c['control_handoff']['rows'][0].__setitem__('sequence',0),lambda c:c['control_handoff']['rows'][-1].__setitem__('input30',0),lambda c:c['control_handoff']['rows'][-1].__setitem__('bias_words',[0,0,0]),lambda c:c['control_handoff']['proof'].__setitem__('load_epoch',0),lambda c:c['control_handoff']['rows'][-1]['after'].__setitem__('engine',True),lambda c:c['control_handoff']['rows'][-1]['after']['force'].__setitem__(0,1000),lambda c:c['control_handoff']['rows'][-1].__setitem__('mode',32768),lambda c:c['control_handoff']['rows'][-1]['original_cycles'].__setitem__('AGS',0),lambda c:c['control_handoff']['proof']['navigation_state'].__setitem__(0,0)]
  for i,change in enumerate(changes):
   with self.subTest(i=i):
    f=copy.deepcopy(self.flight);change(f['flight_continuation']);self.assertFalse(assess(f)['passed'])
