import copy,json,unittest
from pathlib import Path
from unittest.mock import patch
from guidance_hardware_contacts import healthy
from ags_hardware_contact_evidence import assess
from ags_physical_recovery import execute
class ContactAvailabilityTests(unittest.TestCase):
 def test_healthy_contacts_and_zero_masks(self):
  for config in ({},{'output_faults':{}},{'output_faults':{'stuck_on':[0,0],'stuck_off':[0,0]},'mode_fault':'none'}):self.assertTrue(healthy(config))
 def test_malformed_and_nonzero_masks_fail_closed(self):
  for masks in (None,[],{'unknown':[0,0]},{'stuck_on':[False,0]},{'stuck_on':[0]},{'stuck_off':[0,256]},{'stuck_on':[1,0],'stuck_off':[0,128]}):self.assertFalse(healthy({'output_faults':masks}))
  self.assertFalse(healthy(None))
 def test_invalid_qualification_selection_rejected_before_initialization(self):
  with patch('ags_physical_recovery.RecoverySession',side_effect=AssertionError('must not initialize')),self.assertRaises(ValueError):execute(qualify_hardware=1)
 def test_crew_and_rcs_unavailability_blocks_sensor_recovery_atomically(self):
  import test_sensor_recovery as fixture
  for kind in ('disabled','empty',*range(8)):
   m=fixture.SensorRecoveryTests().model();m.restore_quarantined_supply();crew=0o77777
   if kind=='disabled':m.rcs.enabled=False
   elif kind=='empty':m.rcs.fuel=0
   else:crew&=~(1<<kind)
   before=copy.deepcopy(m.snapshot())
   with self.subTest(kind=kind),self.assertRaises(ValueError):m.recover_guidance_sensors(.02,crew_channel32=crew)
   self.assertEqual(before,m.snapshot())
class ContactRecoveryFlights(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.flights=json.loads((Path(__file__).parent/'fixtures/ags_hardware_contacts.json').read_text())
 @classmethod
 def tearDownClass(cls):del cls.flights
 def test_two_original_recovery_flights_and_all_boundaries(self):
  self.assertEqual(set(self.flights),{'short','long'})
  for name,f in self.flights.items():
   with self.subTest(name=name):self.assertTrue(f['passed']);self.assertEqual(len(f['hardware_contact_checks']),86);self.assertTrue(assess(f)['passed'],assess(f))
 def test_corrupted_boundary_evidence_rejected(self):
  for kind in ('missing','mask','mutation','cycles','powered','connected','duplicate'):
   f=copy.deepcopy(self.flights['short']);rows=f['hardware_contact_checks']
   if kind=='missing':rows.pop()
   if kind=='mask':rows[0]['fault']['output_faults']['stuck_on']=[0,0]
   if kind=='mutation':rows[0]['unchanged']=False
   if kind=='cycles':rows[0]['original_after']['LM']+=1
   if kind=='powered':rows[0]['powered']=True
   if kind=='connected':rows[-1]['reconnection_rejected']=False
   if kind=='duplicate':rows[-1]=copy.deepcopy(rows[-2])
   with self.subTest(kind=kind):self.assertFalse(assess(f)['passed'])
