import copy,gzip,json,unittest
from pathlib import Path
from automatic_abort_evidence import assess
class AutomaticAbortEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  with gzip.open(Path(__file__).parent/'fixtures/automatic-abort-components.json.gz','rt') as f:cls.records=json.load(f)
 def test_four_recorded_physical_cases(self):
  for name,plant in self.records.items():
   with self.subTest(name=name):
    result=assess(plant,name);self.assertTrue(result['passed'],result);self.assertFalse(result['historical_hardware_qualification'])
 def test_altered_timing_ownership_power_and_terminal_evidence_fails(self):
  for kind in ('start','source_delay','canard_epoch','tower_epoch','command_owner','contact_owner','charging_delay','contact_velocity','timer_clock','duplicate_request','nonfinite','backup_power','dead_timer_output','failed_motor_burn'):
   with self.subTest(kind=kind):
    name={'backup_power':'backup-only','dead_timer_output':'timers-unpowered','failed_motor_burn':'main-motor-failed'}.get(kind,'nominal');p=copy.deepcopy(self.records[name]);e=p['escape'];s=e['automatic_sequence'];j=e['tower_jettison'];c=e['canard']
    if kind=='start':
     for ch in s['channels'].values():ch['started_at']=e['release_seconds']
    elif kind=='source_delay':s['configuration']['canard_delay_s']=12.
    elif kind in ('canard_epoch','tower_epoch'):
     event=kind.split('_')[0]+'_contact_latched';next(x for x in s['events'] if x['event']==event)['seconds']+=.02
    elif kind=='command_owner':c['command_owner']='crew'
    elif kind=='contact_owner':next(x for x in j['events'] if x['event']=='abort_tower_jettison_requested')['origin']='simulated_crew'
    elif kind=='charging_delay':c['deployed_at']-=.01
    elif kind=='contact_velocity':next(x for x in p['released_bodies'] if x['name']=='CM_ABORT')['velocity_m_s'][0]+=1.
    elif kind=='timer_clock':s['seconds']+=.02
    elif kind=='duplicate_request':e['events'].append(copy.deepcopy(next(x for x in e['events'] if x['event']=='eds_escape_request')))
    elif kind=='nonfinite':p['seconds']=float('nan')
    elif kind=='backup_power':e['power']['channels']['1']['powered']=True
    elif kind=='dead_timer_output':s['outputs']['canard']=True
    elif kind=='failed_motor_burn':e['burned_kg']=1.
    self.assertFalse(assess(p,name)['passed'])
 def test_missing_records_and_unknown_case_fail_closed(self):
  self.assertFalse(assess({},'nominal')['passed']);self.assertFalse(assess(self.records['nominal'],'unknown')['passed'])
if __name__=='__main__':unittest.main()
