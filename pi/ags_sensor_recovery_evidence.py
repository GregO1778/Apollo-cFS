"""Independent delivery-history and blocked-reconnection audit."""
import math
from ags_outage_recovery_evidence import assess as physical
GROUPS=('cdu','pipa','asa','asa_gyro')
def assess(f):
 errors=list(physical(f)['failures'])
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  streak={k:0 for k in GROUPS};prior=None;at_gate=None;by_time={};lost={k:0 for k in GROUPS}
  for row in f['sensor_delivery_receipts']:
   t=row['seconds'];need(type(t) in (int,float) and math.isfinite(t),'Invalid delivery time')
   need(prior is None or abs(t-prior-.02)<1e-8,'Discontinuous sensor delivery history');prior=t
   need(set(row['delivered'])==set(GROUPS),'Missing sensor path')
   for k in GROUPS:
    ok=row['delivered'][k];need(type(ok) is bool,'Invalid delivery flag');streak[k]=streak[k]+1 if ok else 0;lost[k]+=int(not ok)
    need(row['streams'][k]==dict(samples=streak[k],last_seconds=t if ok else None),'Incorrect delivery streak')
   by_time[t]=row
   if t==f['before_connect']['seconds']:at_gate=row
  need(at_gate is not None and at_gate['streams']==f['proof']['sensor_delivery'] and all(x['samples']>=50 for x in at_gate['streams'].values()),'Sensor delivery not qualified at reconnection')
  fault=f['sensor_interruption'];attempts=f['blocked_reconnections']
  if fault is None:need(not attempts and not any(lost.values()),'Unexpected nominal interruption')
  else:
   need(fault in GROUPS and lost[fault]==10 and sum(lost.values())==10,'Fault path or duration mismatch')
   boundary=f['sensor_fresh_boundary'];need(len(attempts)==(2 if boundary['assessment']['passed'] else 3),'Missing rejection attempts')
   for attempt,count in zip(attempts,(0,49)):
    proof=attempt['proof'];row=by_time.get(proof['seconds']);need(attempt['rejected'] and attempt['unchanged'] and not attempt['assessment']['passed'],'Unsafe reconnection during sensor loss')
    need(row is not None and row['streams']==proof['sensor_delivery'] and proof['sensor_delivery'][fault]['samples']==count,'Incorrect rejection boundary')
   bp=boundary['proof'];need(bp['sensor_delivery'][fault]['samples']==50 and bp['sensor_delivery']==by_time[bp['seconds']]['streams'],'Missing fifty-sample boundary')
   need(f['proof']['transfer']['complete_at']>bp['transfer']['complete_at'] and f['physical_load']['seconds']>=bp['seconds'],'Fresh post-fault navigation transfer missing')
   if not boundary['assessment']['passed']:need(attempts[-1]['label']=='navigation-requalification' and attempts[-1]['rejected'] and attempts[-1]['unchanged'] and not attempts[-1]['assessment']['passed'],'Stale navigation was not blocked')
 except (KeyError,TypeError,ValueError,IndexError,OverflowError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
