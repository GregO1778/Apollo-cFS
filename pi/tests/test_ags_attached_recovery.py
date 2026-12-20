import copy,gzip,json,unittest
from pathlib import Path
from ags_attached_recovery_evidence import assess
class AttachedRecoveryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/ags_attached_recovery.json.gz','rt') as f:cls.flight=json.load(f)['flight']
 @classmethod
 def tearDownClass(cls):del cls.flight
 def test_original_reset_navigation_and_control_recovery(self):
  result=assess(self.flight);self.assertTrue(result['passed'],result)
 def test_corrupt_recovery_cannot_pass_from_stored_success_flags(self):
  for kind in ('core','source','transfer','attachment','sensor','hardware','power','clock','navigation','trajectory','reconnection','scope'):
   with self.subTest(kind=kind):
    d=copy.deepcopy(self.flight)
    if kind=='core':d['reset_retention'][0]['after']['memory'][100]^=1
    elif kind=='source':d['power_recovery_checks'][0]['supply_name']='ascent'
    elif kind=='transfer':d['final']['flight_services']['transferred']=True
    elif kind=='attachment':d['final']['propulsion_attachment']['connected']=False
    elif kind=='sensor':d['sensor_delivery_receipts'][1]['delivered']['pipa']=False
    elif kind=='hardware':d['hardware_contact_checks'][0]['sensor_recovery_rejected']=False
    elif kind=='power':d['power_recovery_checks'][0]['sensor_rejected']=False
    elif kind=='clock':d['original_after_outage_cycles']['LM']+=1
    elif kind=='navigation':d['proof']['navigation_epoch']+=100
    elif kind=='trajectory':d['control_steps'][20]['position'][0]+=10
    elif kind=='reconnection':d['final']['guidance_recovery_history'].clear()
    elif kind=='scope':d['attached_recovery']=False
    self.assertFalse(assess(d)['passed'],kind)
if __name__=='__main__':unittest.main()
