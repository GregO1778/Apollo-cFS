import copy,gzip,json,unittest
from pathlib import Path
from eds_transient_evidence import assess
EXPECTED=[dict(seconds=60.,axis='pitch',channel=i,fault='high') for i in (1,2)]
class ScheduledFaultEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/eds-transient-native.json.gz','rt',encoding='utf-8') as f:cls.saved=json.load(f)
 def test_actual_original_execution_delivery_passes_without_claiming_recovery(self):
  r=assess(self.saved,EXPECTED);self.assertTrue(r['passed'],r);self.assertFalse(r['successful_recovery_qualified']);self.assertFalse(r['historical_hardware_qualified'])
 def test_changed_timing_channels_and_outputs_are_rejected(self):
  paths=[(('configuration','eds_rates','sensor_fault_schedule',0,'seconds'),59.),(('configuration','eds_rates','sensor_faults','roll',0),'high'),(('plant','eds_rates','applied_scheduled_faults'),1),(('plant','eds_rates','abort_contact_latched'),False),(('plant','eds_rates','configuration','sensor_faults','pitch',0),'none'),(('plant','escape','released'),False),(('plant','escape','release_seconds'),59.),(('passed',),False)]
  for path,value in paths:
   with self.subTest(path=path):
    p=copy.deepcopy(self.saved);target=p
    for k in path[:-1]:target=target[k]
    target[path[-1]]=value;self.assertFalse(assess(p,EXPECTED)['passed'])
 def test_missing_duplicate_early_or_wrong_sensor_events_rejected(self):
  for mutation in ('missing','duplicate','early','late','wrong-axis','wrong-channel','wrong-epoch','wrong-vote'):
   with self.subTest(mutation=mutation):
    p=copy.deepcopy(self.saved);events=p['plant']['eds_rates']['events'];e=next(x for x in events if x.get('event')=='scheduled_sensor_fault_applied')
    if mutation=='missing':events.remove(e)
    elif mutation=='duplicate':events.append(copy.deepcopy(e))
    elif mutation=='early':e['seconds']=59.
    elif mutation=='late':e['seconds']=61.
    elif mutation=='wrong-axis':e['axis']='roll'
    elif mutation=='wrong-channel':e['channel']=3
    elif mutation=='wrong-epoch':e['scheduled_seconds']=59.
    else:next(x for x in events if x.get('event')=='rate_abort_contact_latched')['seconds']=59.
    self.assertFalse(assess(p,EXPECTED)['passed'])
 def test_absent_sections_fail_closed(self):
  for key in ('configuration','plant','passed'):
   p=dict(self.saved);del p[key];self.assertFalse(assess(p,EXPECTED)['passed'])
if __name__=='__main__':unittest.main()
