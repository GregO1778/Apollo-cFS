"""Injected retained-memory readback fault: verify the real recovery gate stops.

Only the diagnostic readback is perturbed. No original memory is patched and
no successful reboot of erased core is claimed.
"""
import copy,math
from ags_physical_recovery import resume
from ags_guidance_loss_evidence import coast
import retained_core_evidence

def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  target=f['core_fault'];need(target in ('LM','AGS'),'Unknown target');records=f['retention_records'];bad=[x for x in records if not x['assessment']['passed']]
  need(len(bad)==1 and bad[0]['computer']==target,'Incorrect retention loss detection');r=bad[0];expected=list(r['before']['memory'])
  if target=='LM':expected[2]=expected[5];expected[5]=0o4000
  expected[256]^=1;need(r['after']['memory']==expected and r['before']['cycles']==r['after']['cycles'],'Fault injection differs from single observed bit')
  need('retained-core reset contract' in f['error'],'Wrong failure stopped recovery')
  a=f['before'];b=f['after'];q=b['guidance_quarantine'];need(q['core_loss']==[target] and q['sensor_delivery']=='cold_core_lost' and not q['navigation_valid'] and not q['automatic_restart_permitted'],'Observed core loss was not latched')
  need(f['cycles_before']==f['cycles_after'] and f['sequence_before']==f['sequence_after'],'Computer advanced after integrity loss')
  need(abs(b['seconds']-a['seconds']-3.02)<1e-8 and not b['engine_on'] and b['stage_events']==a['stage_events'] and b['fuel_kg']==a['fuel_kg'] and b['rcs']['fuel_kg']==a['rcs']['fuel_kg'],'Unsafe fault propagation or resource replacement')
  predicted=coast(a['position_m']+a['velocity_m_s'],3.02,4.9028e12);need(math.dist(predicted[:3],b['position_m'])<.001 and math.dist(predicted[3:],b['velocity_m_s'])<.00001,'Fault containment trajectory mismatch')
  need(len(f['attempts'])==3 and all(x['rejected'] and x['unchanged'] and 'Cold-core' in x['error'] for x in f['attempts']),'Recovery not blocked by integrity latch')
 except (KeyError,ValueError,TypeError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,cold_boot_qualified=False)

def execute(args,target):
 s,p=args[:2]
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 before=p.snapshot();cycles={n:state(n)['cycles'] for n in ('LM','AGS')};sequence=s.sequence
 capture=retained_core_evidence.capture;count=0
 def damaged(session,name):
  nonlocal count
  row=capture(session,name)
  if name==target:
   count+=1
   if count==2:row['memory'][256]^=1
  return row
 error='';retained_core_evidence.capture=damaged
 try:
  try:resume(*args,voltage_transient=True)
  except ValueError as exc:error=str(exc)
 finally:retained_core_evidence.capture=capture
 if not (getattr(p,'guidance_quarantine',{}) or {}).get('core_loss'):return dict(passed=False,error=error)
 p.coast_without_guidance(.02);attempts=[]
 for operation in (p.restore_quarantined_supply,lambda:p.recover_guidance_sensors(.02),lambda:p.reconnect_guidance({})):
  prior=p.snapshot();message=''
  try:operation()
  except ValueError as exc:message=str(exc)
  attempts.append(dict(rejected=bool(message),unchanged=prior==p.snapshot(),error=message))
 result=dict(core_fault=target,readback_injection=True,error=error,before=before,after=p.snapshot(),cycles_before=cycles,cycles_after={n:state(n)['cycles'] for n in cycles},sequence_before=sequence,sequence_after=s.sequence,retention_records=s.reset_retention,attempts=attempts)
 result['audit']=assess(result);result['passed']=result['audit']['passed'];return result
