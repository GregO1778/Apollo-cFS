import copy,unittest
from lm_retained_docking_evidence import compare,backup_observation_scope

def fixture():
 body=dict(configuration=dict(main_engine_control='pgns',ascent_engine=dict(control='pgns')),main_engine_control='pgns',ascent_engine=dict(control='pgns',authority='pgns'),position_m=[1.,2.,3.])
 cpu=dict(sensors=dict(cdu=[0,0,0]),**{k:0 for k in ('pc','a','l','q','eb','fb')})
 link=dict(backend='native',ags_feedback_connected=False,ags_cycles=None,navigation=None,ags_control_sample=dict(seconds=1.,discretes=0o777777,source='inactive native fallback'))
 c=dict(target=copy.deepcopy(body),records=dict(departure=dict(original_cutoff_state=copy.deepcopy(cpu)),arrival_braking=dict(original_cutoff_state=copy.deepcopy(cpu)),active_lm=dict(state=copy.deepcopy(cpu),link=copy.deepcopy(link))),post_docking_departure={phase:dict(lm=copy.deepcopy(body),link=copy.deepcopy(link)) for phase in ('before','after')},rows=[dict(seconds=1.,fuel_kg=84.)])
 n=dict(trace=[],vehicle=copy.deepcopy(body),acceptance={},mission_context={},continuation=c);a=copy.deepcopy(n)
 for l in links(a):l.update(backend='cfs',ags_feedback_connected=True);l['ags_control_sample'].update(source='cfs',discretes=261629)
 return n,a

def links(f):
 c=f['continuation'];return [c['records']['active_lm']['link']]+[c['post_docking_departure'][p]['link'] for p in ('before','after')]

def bodies(f):
 c=f['continuation'];return [f['vehicle'],c['target']]+[c['post_docking_departure'][p]['lm'] for p in ('before','after')]

class BackupScopeTests(unittest.TestCase):
 def test_inactive_nonreference_words_preserved_and_scope_explicit(self):
  n,a=fixture();old=copy.deepcopy((n,a));r=backup_observation_scope(n,a)
  self.assertTrue(r['valid']);self.assertFalse(r['original_ags_output_parity_available']);self.assertEqual(len(r['observations']),3)
  self.assertEqual(r['observations'][0]['native_discretes'],262143);self.assertEqual(r['observations'][0]['cfs_discretes'],261629)
  self.assertTrue(all(compare(n,a).values()));self.assertEqual((n,a),old)
 def test_active_engine_or_sequencer_cannot_be_exempted(self):
  for side in (0,1):
   for field in ('configured_control','authority','atca','ces','missing_configuration'):
    n,a=fixture()
    for b in bodies((n,a)[side]):
     if field=='configured_control':b['configuration']['ascent_engine']['control']='selected'
     if field=='authority':b['ascent_engine']['authority']='ags'
     if field=='atca':b['configuration']['ags_atca']={}
     if field=='ces':b['ces_sequence']={}
     if field=='missing_configuration':del b['configuration']['main_engine_control']
    self.assertFalse(backup_observation_scope(n,a)['valid'],(side,field));self.assertFalse(all(compare(n,a).values()))
 def test_owned_navigation_or_feedback_requires_real_reference(self):
  for field,value in [('ags_cycles',0),('ags_feedback_connected',True),('navigation',{})]:
   n,a=fixture();links(n)[0][field]=value;self.assertFalse(all(compare(n,a).values()))
  n,a=fixture();links(a)[0]['navigation']={};self.assertFalse(all(compare(n,a).values()))
 def test_actual_native_ags_or_provider_words_still_must_match(self):
  for source in ('native FP8','native provider'):
   n,a=fixture()
   for l in links(n):l['ags_control_sample']['source']=source
   self.assertFalse(all(compare(n,a).values()))
   for l in links(n):l['ags_control_sample']['discretes']=261629
   self.assertTrue(all(compare(n,a).values()))
 def test_inactive_scope_does_not_hide_physics_or_time_errors(self):
  for field in ('position','sample_epoch','flight_sample'):
   n,a=fixture()
   if field=='position':a['continuation']['target']['position_m'][0]+=1
   if field=='sample_epoch':links(a)[1]['ags_control_sample']['seconds']+=.02
   if field=='flight_sample':a['continuation']['rows'][0]['fuel_kg']+=1
   self.assertFalse(all(compare(n,a).values()),field)
 def test_unknown_sources_and_invalid_words_fail_closed(self):
  for side in (0,1):
   for value in (-1,262144,True,'262143'):
    n,a=fixture();links((n,a)[side])[0]['ags_control_sample']['discretes']=value
    self.assertFalse(all(compare(n,a).values()))
  n,a=fixture();links(n)[0]['ags_control_sample']['source']='unknown';self.assertFalse(all(compare(n,a).values()))
if __name__=='__main__':unittest.main()
