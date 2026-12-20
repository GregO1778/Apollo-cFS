"""Independent delivery/causality audit for the declared two-sensor test.

A pass covers scheduled sensor fault delivery, not successful abort recovery.
The crew-gated recovery is assessed separately and must not be inferred here.
"""
import math

def assess(flight,expected_schedule):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 try:
  need(len(expected_schedule)==2 and {x['channel'] for x in expected_schedule}=={1,2} and all(x['axis']=='pitch' and x['fault']=='high' for x in expected_schedule) and expected_schedule[0]['seconds']==expected_schedule[1]['seconds'],'Declared two-pitch-sensor injection required')
  c=flight['configuration']['eds_rates'];p=flight['plant'];eds=p['eds_rates'];escape=p['escape'];events=eds['events'];requested_time=expected_schedule[0]['seconds']
  need(type(requested_time) in (int,float) and math.isfinite(requested_time) and requested_time>0,'Finite positive injected epoch required')
  need(flight['passed'] is True and p['fault'] is None,'Healthy original AS512 execution required')
  need(c['sensor_fault_schedule']==expected_schedule,'Input schedule differs from independent reference')
  need(c['sensor_faults']=={axis:['none']*3 for axis in ('roll','pitch','yaw')},'Preexisting sensor faults not allowed in this case')
  applied=[x for x in events if x.get('event')=='scheduled_sensor_fault_applied'];need(len(applied)==2 and eds['applied_scheduled_faults']==2,'Missing or duplicate fault application')
  for actual,expected in zip(applied,expected_schedule):
   need(all(actual[k]==expected[k] for k in ('axis','channel','fault')) and actual['scheduled_seconds']==expected['seconds'],'Applied sensor differs from requested fault')
   need(math.isfinite(actual['seconds']) and 0<=actual['seconds']-expected['seconds']<=.02000001,'Fault applied before request or outside one physical sample')
  latched=[x for x in events if x.get('event')=='rate_abort_contact_latched'];need(len(latched)==1,'Exactly one actual EDS vote required')
  if len(latched)==1 and len(applied)==2:
   t=latched[0]['seconds'];need(t==applied[0]['seconds']==applied[1]['seconds'] and latched[0]['axes']==['pitch'],'Abort did not follow the injected two-sensor vote')
   need(eds['abort_contact_latched'] is True,'Latched abort lost during later flight')
   request=[x for x in escape['events'] if x['event']=='eds_escape_request'];need(len(request)==1,'Exactly one downstream request required')
   if len(request)==1:need(0<=request[0]['seconds']-t<=.02000001,'Downstream request bypassed or lagged actual vote')
   releases=[x for x in escape['events'] if x['event']=='cm_tower_release'];need(len(releases)==1 and escape['released'],'Actual escape release required')
   if len(releases)==1 and len(request)==1:
    fired=[x['fired_at'] for x in escape['power']['channels'].values() if x['fired_at'] is not None]
    need(bool(fired) and abs(releases[0]['seconds']-min(fired))<1e-8 and releases[0]['seconds']>request[0]['seconds'],'Release bypassed physical firing delay')
    need(escape['release_seconds']==releases[0]['seconds']<p['seconds'],'Escape clock continuity differs')
  final=eds['configuration']['sensor_faults'];need(final==dict(roll=['none']*3,pitch=['high','high','none'],yaw=['none']*3),'Delivered faults were changed after injection')
 except (KeyError,TypeError,ValueError,IndexError,OverflowError) as exc:errors.append('Incomplete scheduled-fault evidence: '+str(exc))
 return dict(passed=not errors,failures=errors,scope='Scheduled two-sensor EDS fault delivery and abort-request/release causality only',successful_recovery_qualified=False,historical_hardware_qualified=False)
