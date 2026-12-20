"""Independent checks for the declared source-timed mission escape cases."""
import math
from escape_recovery_evidence import assess as recovery

def assess(plant,case):
 errors=[]
 def finite(x):
  if isinstance(x,float):return math.isfinite(x)
  if isinstance(x,dict):return all(finite(v) for v in x.values())
  if isinstance(x,(list,tuple)):return all(finite(v) for v in x)
  return True
 def need(ok,reason):
  if not ok:errors.append(reason)
 try:
  need(finite(plant),'Nonfinite evidence')
  if case not in ('nominal','backup-only','timers-unpowered','main-motor-failed'):raise ValueError('Unknown automatic abort qualification case')
  e=plant['escape'];s=e['automatic_sequence'];j=e['tower_jettison'];c=e['canard'];cfg=s['configuration'];outputs=s['outputs'];need(plant['fault'] is None,'Parent vehicle fault')
  requests=[x['seconds'] for x in e['events'] if x['event']=='eds_escape_request'];need(len(requests)==1 and e['requested'],'Actual unique abort request required');start=requests[0]
  need(e['released'] and e['release_seconds']>start,'Distinct actual capsule release required')
  need(cfg['canard_delay_s']==11. and cfg['tower_delay_s']==14.,'Source timing changed')
  need(abs(s['seconds']-plant['seconds'])<1e-8,'Timer/vehicle clock mismatch')
  need(j['configuration']['simulated_crew_delay_s'] is None and 'simulated_crew_qualification' not in j,'Competing tower command owner')
  need(c['command_owner']=='automatic_abort','Canard command ownership mismatch')
  if case=='timers-unpowered':
   need(all(not ch['powered'] and ch['started_at'] is None for ch in s['channels'].values()),'Dead timers must not run')
   need(not any(outputs.values()) and not j['requested'] and not j['released'] and c['pending_command_s'] is None and c['deployed_at'] is None,'Unpowered automatic actuation')
   body=next(b for b in plant['released_bodies'] if b['name']=='CM_ESCAPE');need(body['terminal'] and body['impact'] is not None,'Retained failed recovery contact required')
  else:
   active=[ch for ch in s['channels'].values() if ch['powered'] and not ch['failed']]
   need(bool(active) and all(abs(ch['started_at']-start)<1e-8 for ch in active),'Timer did not start from abort request')
   for name,delay in (('canard',11.),('tower',14.)):
    events=[x for x in s['events'] if x['event']==name+'_contact_latched'];need(len(events)==1 and outputs[name] and abs(events[0]['seconds']-start-delay)<1e-7,'Wrong '+name+' contact epoch')
   commands=[x for x in j['events'] if x['event']=='abort_tower_jettison_requested'];need(len(commands)==1 and commands[0]['origin']=='automatic_abort' and abs(commands[0]['seconds']-start-14.)<1e-7,'Tower command not source-timed automatic contact')
   need(abs(c['pending_command_s']-start-11.)<1e-7,'Canard command not source-timed automatic contact')
   if case=='main-motor-failed':
    body=next(b for b in plant['released_bodies'] if b['name']=='CM_ESCAPE');need(e['burned_kg']==0 and body['terminal'] and body['impact'] is not None and not j['released'] and j['motor']['burned_kg']==0,'Failed motor/terminal containment failed')
   else:
    need(recovery(plant,require_contact=True)['passed'],'Continuous recovery ledger failed')
    delay=min(ch['delay_s'] for ch in c['power']['channels'].values() if ch['powered'] and not ch['failed'])
    need(abs(c['deployed_at']-start-11.-delay)<1e-7,'Canard firing delay bypassed')
    delay=min(ch['delay_s'] for ch in j['power']['channels'].values() if ch['powered'] and not ch['failed'])
    need(abs(j['record']['seconds']-start-14.-delay)<1e-7,'Tower firing delay bypassed')
    if case=='backup-only':
     stores=[e['power'],c['power'],j['power']]+list(e['recovery']['power'].values())
     need(not s['channels']['1']['powered'] and s['channels']['2']['powered'],'Timer backup supply selection mismatch')
     need(all(not store['channels']['1']['powered'] and store['channels']['2']['powered'] for store in stores),'Firing backup supply selection mismatch')
 except (KeyError,IndexError,TypeError,ValueError,StopIteration) as exc:errors.append('Incomplete automatic abort evidence: '+str(exc))
 return dict(passed=not errors,failures=errors,historical_hardware_qualification=False)
