import copy,gzip,json,unittest,gc
from pathlib import Path
from ags_gyro_calibration_evidence import assess
class GyroCalibrationTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/ags_gyro_calibration.json.gz','rt') as f:cls.flight=json.load(f)
 @classmethod
 def tearDownClass(cls):del cls.flight;gc.collect()
 def test_original_calibration_and_fresh_control_return(self):
  self.assertEqual(assess(self.flight),{'passed':True,'failures':[]})
 def test_altered_evidence_is_rejected(self):
  root=('flight_continuation',);d=root+('damping',);g=root+('gyro_calibration',);c=root+('return_control',)
  cases=[
   ('damping rate estimate',d+('estimated_deadband_rad_s',),.01),
   ('missing microsteps',d+('microsteps',),[]),
   ('damping authority',d+('microsteps',0,'input31'),0o77777),
   ('micro clock',d+('microsteps',0,'sequence'),0),
   ('pulse delivery',d+('microsteps',0,'signal','asa_gyro',0),-123),
   ('physical impulse',d+('microsteps',2,'after','jet_impulses',0),-1),
   ('calibration bias',g+('injected_bias_rad_s',0),0),
   ('calibration authority',g+('rows',0,'input30'),0),
   ('calibration gyro count',g+('rows',3,'after','gyro_total',0),-1),
   ('calibration clock',g+('rows',3,'original_cycles','AGS'),0),
   ('physical rate reset',g+('rows',4,'after','rate',0),0),
   ('freefall force',g+('rows',5,'after','force',0),1),
   ('refueling',g+('rows',6,'after','fuel'),99999),
   ('lost attitude samples',g+('samples',),[]),
   ('missing mode alignment',g+('rows',100,'original','mode'),114688),
   ('forged final correction',g+('original_after','gyro_words',0),0),
   ('stale final navigation',c+('control_handoff','proof','load_epoch'),-99999),
   ('lost return compensation',c+('control_handoff','rows',0,'gyro_words',0),0),
  ]
  for name,path,value in cases:
   with self.subTest(name=name):
    f=copy.deepcopy(self.flight);target=f
    for key in path[:-1]:target=target[key]
    target[path[-1]]=value;self.assertFalse(assess(f)['passed'],name);del f
 def test_missing_sections_fail_closed(self):
  for name in ('damping','gyro_calibration','return_control','prefix'):
   f=dict(self.flight);f['flight_continuation']=dict(f['flight_continuation']);del f['flight_continuation'][name]
   self.assertFalse(assess(f)['passed'],name)
if __name__=='__main__':unittest.main()
