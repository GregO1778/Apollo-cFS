"""Original retained recovery after modeled bus bounce, then declared core loss.

The core-loss phase verifies containment only; it neither erases original memory
nor claims a successful cold boot or post-loss mission continuation.
"""
import copy,math
from ags_retained_recovery import RecoverySession
from ags_powered_abort import execute as abort
from ags_physical_recovery import resume
from ags_sensor_recovery_evidence import assess as recovery_audit
from guidance_voltage import estimate
from ags_guidance_loss_evidence import coast

def assess(f):
 errors=list(recovery_audit(f)['failures'])
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  c=f['cold_core_containment'];need(c['before']==f['final'] and c['cycles_before']==c['cycles_after'] and c['sequence_before']==c['sequence_after'],'Disconnected cold-loss containment')
  need(len(c['samples'])==30 and len(c['attempts'])==3,'Incomplete cold-loss evidence');previous=c['before']
  for row in c['samples']:
   q=row['guidance_quarantine'];need(q['core_loss']==['AGS','LM'] and q['sensor_delivery']=='cold_core_lost' and not q['navigation_valid'] and not q['automatic_restart_permitted'],'Cold loss not latched')
   need(not row['engine_on'] and row['fuel_kg']==previous['fuel_kg'] and row['rcs']['fuel_kg']==previous['rcs']['fuel_kg'] and row['stage_events']==previous['stage_events'],'Cold loss fired or replaced vehicle')
   predicted=coast(previous['position_m']+previous['velocity_m_s'],.02,4.9028e12)
   need(abs(row['seconds']-previous['seconds']-.02)<1e-8 and math.dist(predicted[:3],row['position_m'])<.001 and math.dist(predicted[3:],row['velocity_m_s'])<.00001,'Cold coast trajectory mismatch');previous=row
  need(c['after']==previous and c['after']['flight_services']['guidance_power_available'],'Healthy power not restored before cold-loss rejection')
  for row in c['attempts']:need(row['rejected'] and row['unchanged'] and 'Cold-core' in row['error'],'Cold loss did not block recovery')
 except (KeyError,TypeError,ValueError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,cold_boot_qualified=False,flight_calibrated=False)

def execute(bridge=None,*,core_fault=None):
 if core_fault not in (None,'LM','AGS'):raise ValueError('Unknown core-loss target')
 s=RecoverySession(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization=initial)
 def recover(*args):
  if core_fault is not None:
   from guidance_core_fault import execute as fault_execute
   return fault_execute(args,core_fault)
  f=resume(*args,voltage_transient=True);p=args[1]
  if not f['passed']:return f
  def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
  before=p.snapshot();cycles={n:state(n)['cycles'] for n in ('LM','AGS')};sequence=s.sequence
  p.declare_guidance_core_loss(('LM','AGS'));samples=[]
  for i in range(30):
   if i==10:p.energize_quarantined_supply()
   p.coast_without_guidance(.02);samples.append(p.snapshot())
  attempts=[]
  for operation in (p.restore_quarantined_supply,lambda:p.recover_guidance_sensors(.02),lambda:p.reconnect_guidance({})):
   prior=p.snapshot();error=''
   try:operation()
   except ValueError as exc:error=str(exc)
   attempts.append(dict(rejected=bool(error),unchanged=prior==p.snapshot(),error=error))
  f['cold_core_containment']=dict(before=before,after=p.snapshot(),samples=samples,attempts=attempts,cycles_before=cycles,cycles_after={n:state(n)['cycles'] for n in cycles},sequence_before=sequence,sequence_after=s.sequence)
  f['transient_audit']=assess(f);f['passed']=f['passed'] and f['transient_audit']['passed'];return f
 return abort(s,initial,duration=90,guidance_voltage=estimate(),recovery=recover)
