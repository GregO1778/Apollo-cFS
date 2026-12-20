"""Persistent, exclusive original-engine cFS console. Simulation time, not realtime.

One telemetry owner; no implicit reset, command retry, or native fallback.
Exported journals describe confirmed operations, not restorable checkpoints.
"""
import copy,json,math,os,threading,time,uuid
from pathlib import Path
from collections import deque,OrderedDict
from datetime import datetime,timezone
from fractions import Fraction
from cfs_vehicle import Bridge,check_barrier,vehicle_slice,deliver_navigation
from lunar_environment import LunarEnvironment
from navigation_link import NavigationLink
from cdu_zero_link import CduZeroLink
from reference_frames import AttitudeCduLink
from original_cfs_client import TARGETS
from deda_controls import request as deda_request
from dsky_controls import key_events,hold_ticks,RELEASE_TICKS
from sustained_run import limits as run_limits,RunTiming
from procedure_schedule import validate,tick,resolve,apply_event,VehicleProcedure
from boundary_recording import BoundaryRecording
from cfs_mission_capture import Capture,source_manifest,definition_identities
import fleet_checkpoint as checkpoint

class LiveCfs:
 def __init__(self,bridge_factory=Bridge,recording_directory=None,runtime_identity=None,identity_check=None):
  self.identity_check=identity_check;self.reset_history=[];self.runtime_identity=copy.deepcopy(runtime_identity);self.replay_origin=None;self.replay_log=[];self.replay_error='Connect a pristine identified runtime';self.last_restore=None
  self.factory=bridge_factory;self.bridge=None;self.operation=threading.Lock();self.guard=threading.RLock();self.stop=threading.Event()
  self.sequence=0;self.revision=0;self.session_id=str(uuid.uuid4());self.controller_id=self.session_id;self.fault=None;self.pause_uncertain=False;self.busy=False;self.closed=False;self.confirmed_at=None
  self.recovery=None;self.recovery_evidence_error=None;self._active_request=None
  self.vehicle=None;self.vehicle_started_at=None;self.link=None;self.zero=None;self.attitude=None;self.last_procedure=None;self.last_key=None;self.last_deda=None;self.last_run=None
  self.recording_directory=recording_directory;self.recording=None;self.wire_recording=None
  self.receipts=OrderedDict();self.journal=deque(maxlen=2000);self.total_operations=0;self.cache={};self._publish()
 def _publish(self):
  with self.guard:
   self.cache=dict(runtime='Linux cFS original engines',controller_id=self.controller_id,session_id=self.session_id,connected=self.bridge is not None,sequence=self.sequence,seconds=self.sequence/50,revision=self.revision,busy=self.busy,fault=self.fault,closed=self.closed,computers=copy.deepcopy(self.bridge.states) if self.bridge else {},vehicle=self.vehicle.snapshot() if self.vehicle else None,vehicle_started_at=self.vehicle_started_at,navigation=self.link.snapshot() if self.link else None,attitude_cdu=self.attitude.snapshot() if self.attitude else None,last_procedure=copy.deepcopy(self.last_procedure),all_computers_paused=bool(not self.pause_uncertain and self.bridge and len(self.bridge.states)==4 and all(s['paused']==1 for s in self.bridge.states.values())),journal_entries=len(self.journal),total_operations=self.total_operations,full_mission_validated=False,checkpoint_restore_supported=bool(self.runtime_identity))
   self.cache['reset_history']=copy.deepcopy(self.reset_history)
   self.cache['checkpoint']=dict(available=bool(self.runtime_identity and self.replay_origin is not None and not self.replay_error and not self.fault and self.bridge),reason=self.replay_error,operations=len(self.replay_log),method='deterministic replay',last_restore=copy.deepcopy(self.last_restore))
   self.cache['last_run']=copy.deepcopy(self.last_run)
   self.cache['last_deda']=copy.deepcopy(self.last_deda)
   self.cache['last_key']=copy.deepcopy(self.last_key)
   self.cache['recovery']=copy.deepcopy(self.recovery)
   self.cache['recovery_evidence_error']=self.recovery_evidence_error
   self.cache['transport']=self.bridge.diagnostics() if self.bridge and hasattr(self.bridge,'diagnostics') else None
 def snapshot(self):
  with self.guard:
   s=copy.deepcopy(self.cache);s['telemetry_age_seconds']=None if self.confirmed_at is None else max(0,time.monotonic()-self.confirmed_at)
   s['recording']=self.recording.status() if self.recording else None
   s['wire_recording']=self.wire_recording.status() if self.wire_recording else None
   return s
 def _confirmed(self):self.confirmed_at=time.monotonic();self._publish()
 def _refresh(self):
  before=copy.deepcopy(self.bridge.states)
  ticks={n:s['scheduler_ticks'] for n,s in before.items()}
  self.bridge.wait(lambda:len(self.bridge.states)==4 and all(self.bridge.states[n]['scheduler_ticks']>ticks.get(n,-1) for n in TARGETS))
  check_barrier(self.bridge.states,self.sequence)
  if any(self.bridge.states[n]['command_count']!=s['command_count'] or self.bridge.states[n]['cycles']!=s['cycles'] for n,s in before.items()):raise ValueError('cFS changed outside this console; ownership or runtime lost')
  self._confirmed()
 def refresh(self):
  if not self.operation.acquire(False):return self.snapshot()
  try:
   if self.bridge and not self.fault:self._refresh()
  except Exception as e:self._fail(e)
  finally:self.operation.release()
  return self.snapshot()
 def request_pause(self):
  self.stop.set()
  # A running command observes this at the next complete barrier. Pause is never
  # reported confirmed merely because this cancellation flag was accepted.
  if self.operation.acquire(False):
   try:self._pause()
   finally:self.operation.release()
  return dict(pause_requested=True,state=self.snapshot())
 def _save_recovery(self):
  if not self.recovery or self.recording_directory is None:return
  try:
   directory=Path(self.recording_directory);directory.mkdir(parents=True,exist_ok=True)
   path=directory/('recovery-'+self.session_id+'.json');temporary=path.with_suffix('.tmp')
   payload=dict(session_id=self.session_id,recovery=self.recovery,journal=list(self.journal),restorable_checkpoint=False)
   with temporary.open('w',encoding='utf-8') as stream:
    json.dump(payload,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
   temporary.replace(path);self.recovery_evidence_error=None
  except Exception as error:self.recovery_evidence_error=str(error)
 def _quarantine(self,error):
  # Capture before cleanup changes telemetry or a failed input can be mistaken
  # for a rolled-back operation. Preserve the first incident across disconnect.
  if self.recovery is None:
   self.recovery=dict(required=True,reason=str(error),utc=datetime.now(timezone.utc).isoformat(),
       last_complete_sequence=self.sequence,last_confirmed_state=copy.deepcopy(self.cache),
       observed_before_pause=copy.deepcopy(self.bridge.states) if self.bridge else {},
       failed_request=copy.deepcopy(self._active_request),pause_confirmed=False,
       transport_at_failure=self.bridge.diagnostics() if self.bridge and hasattr(self.bridge,'diagnostics') else None,
       continuation_supported=False,requires_fresh_runtime=True)
   self._save_recovery()
 def _pause(self):
  if not self.bridge:
   self._publish();return True
  errors=[]
  if self.pause_uncertain and hasattr(self.bridge,'observe_for_recovery'):
   try:self.bridge.observe_for_recovery()
   except Exception as error:errors.append('Recovery telemetry: '+str(error))
  if self.bridge:
   for n in TARGETS:
    try:self.bridge.command(n,'pause')
    except Exception as e:errors.append(n+': '+str(e))
  if errors:
   self._quarantine('Pause unconfirmed: '+'; '.join(errors))
   self.fault=(self.fault+'; ' if self.fault else '')+'Pause unconfirmed: '+'; '.join(errors)
   # Cached paused flags cannot prove cleanup after a lost connection.
   self.pause_uncertain=True;self._publish()
  else:self.pause_uncertain=False;self._confirmed()
  if self.recovery:
   self.recovery['pause_confirmed']=not errors
   self.recovery['observed_after_pause']=copy.deepcopy(self.bridge.states)
   self._save_recovery();self._publish()
  return not errors
 def _finish_wire(self):
  if self.wire_recording and self.wire_recording.active:
   if self.fault:self.wire_recording.abort(self.fault)
   else:self.wire_recording.finish()
 def _fail(self,error):
  if self.wire_recording and self.wire_recording.active:self.wire_recording.abort(error)
  self._quarantine(error);self.fault=str(error);self._pause();self._publish()
 def _input_allowed(self,event):
  p=dict(name='manual input',duration=.02,events=[dict(at=0,**event)],checks=[dict(at=0,computer='LM',path=['paused'],equals=1)])
  validate(p)
  if self.vehicle:VehicleProcedure(p,.02,bool(self.link),False,asa_gyro=self.vehicle.asa_gyro is not None,radar_resolver=self.vehicle.radar.lgc_controlled)
  if self.link and event['computer']=='AGS' and (event['action']=='ags_packet' and event['address'] in (0,1,2,0o17) or event['action'] in ('input','input_bit') and (event['address']&511) in (0,1,2,4,15)):raise ValueError('Input conflicts with navigation/common zero')
  if self.attitude and (event['computer']=='LM' and (event['action']=='shared_cdu' or event['action']=='pulse' and 0o32<=event['address']<=0o34) or event['computer']=='AGS' and event['action'] in ('input','input_bit','ags_packet') and event['address']&511<=2):raise ValueError('Input conflicts with automatic attitude')
 def _advance(self):
  if self.wire_recording and not self.wire_recording.active:raise ValueError('Raw capture ended; reset the fleet before further execution')
  self._hardware_started=True
  next_sequence=self.sequence+1
  if next_sequence>=2**31:raise ValueError('Step sequence exhausted')
  if self.vehicle:
   candidate=vehicle_slice(self.bridge,copy.deepcopy(self.vehicle),next_sequence,self.link,self.zero,self.attitude)
   self.vehicle=candidate
  else:
   for n in TARGETS:self.bridge.command(n,'step',next_sequence,2)
   check_barrier(self.bridge.states,next_sequence);deliver_navigation(self.bridge,next_sequence,self.link,self.zero,self.attitude)
  self.sequence=next_sequence
  if self.wire_recording:self.wire_recording.barrier(next_sequence)
  self._confirmed()
  if self.recording and self.recording.active:self.recording.append('barrier',self.snapshot())
 def _key(self,c):
  press,release=key_events(c.get('computer'),c.get('key'))
  hold=hold_ticks(c.get('key'),c.get('hold_seconds'))
  self._input_allowed(press);self._input_allowed(release)
  self.last_key=dict(computer=c['computer'],key=c['key'],start_sequence=self.sequence,
                     complete=False,cancelled=False,release_confirmed=False,hold_seconds=hold/50)
  self._hardware_started=True;error=None
  try:
   apply_event(self.bridge,press)
   for _ in range(hold):
    if self.stop.is_set():break
    self._advance()
  except Exception as failure:error=failure
  # Release is an explicit cleanup command even when Pause interrupts the hold.
  # A failure cannot be retried automatically or treated as a completed key.
  try:
   apply_event(self.bridge,release);self.last_key['release_confirmed']=True
  except Exception as failure:
   if error:raise RuntimeError(str(error)+'; DSKY release unconfirmed: '+str(failure)) from error
   raise
  if error:raise error
  for _ in range(RELEASE_TICKS):
   if self.stop.is_set():break
   self._advance()
  self.last_key.update(complete=not self.stop.is_set(),cancelled=self.stop.is_set(),
                       end_sequence=self.sequence)
 def _run(self,c):
  count,wall_limit=run_limits(c.get('seconds'),c.get('wall_seconds',300))
  paced=c.get('pace',False)
  if type(paced) is not bool:raise ValueError('Run pace must be boolean')
  timing=RunTiming(time.monotonic(),self.sequence,count,wall_limit)
  self.last_run=timing.data;self.last_run.update(paced=paced,late_intervals=0,maximum_lateness_seconds=0.0);self._publish()
  try:
   for _ in range(count):
    if self.stop.is_set():
     self.last_run['status']='cancelled';break
    if time.monotonic()-timing.start>=wall_limit:
     self.last_run['status']='wall_limit';break
    before=time.monotonic()
    self._advance()
    after=time.monotonic();timing.update(before,after)
    if paced:
     deadline=timing.start+self.last_run['completed_intervals']/50
     lateness=max(0.0,after-deadline)
     self.last_run['late_intervals']+=int(lateness>0)
     self.last_run['maximum_lateness_seconds']=max(self.last_run['maximum_lateness_seconds'],lateness)
     # A timed wait can return early; only the clock or cancellation ends pacing.
     while not self.stop.is_set():
      remaining=deadline-time.monotonic()
      if remaining<=0 or self.stop.wait(remaining):break
     timing.elapsed(time.monotonic())
    self._publish()
   else:self.last_run['status']='completed'
  except Exception:
   self.last_run['status']='faulted';raise
  finally:
   timing.elapsed(time.monotonic())
   self.last_run['end_sequence']=self.sequence
   self._publish()
 def _deda(self,c):
  operation=c.get('operation');payload=deda_request(operation,c.get('address'),c.get('value'))
  if 'deda_digits' not in self.bridge.states['AGS']['state']:
   raise ValueError('DEDA requires the updated original AGS cFS runtime')
  self.last_deda=dict(operation=operation,address=c.get('address'),value=c.get('value'),
                      complete=False,cancelled=False,release_confirmed=False,start_sequence=self.sequence)
  def advance(count):
   for _ in range(count):
    if self.stop.is_set():return False
    self._advance()
   return not self.stop.is_set()
  self._hardware_started=True;error=None
  try:
   # Clear first for a fresh address/data shift-register transaction.
   bit=12 if operation=='hold' else 13
   self.bridge.command('AGS','input_bit',(bit<<9)|5,0)
   if advance(55):
    self.bridge.command('AGS','input_bit',(bit<<9)|5,1)
    if advance(55) and payload:
     self.bridge.command('AGS',*payload)
     advance(55)
  except Exception as failure:error=failure
  # Release only DEDA keys, preserving other spacecraft discrete inputs.
  release_errors=[]
  for bit in (10,11,12,13):
   try:self.bridge.command('AGS','input_bit',(bit<<9)|5,1)
   except Exception as failure:release_errors.append(str(failure))
  self.last_deda['release_confirmed']=not release_errors
  if release_errors:raise RuntimeError((str(error)+'; ' if error else '')+'DEDA release unconfirmed: '+'; '.join(release_errors)) from error
  if error:raise error
  self.last_deda.update(complete=not self.stop.is_set(),cancelled=self.stop.is_set(),end_sequence=self.sequence)
 def _execute(self,c):
  name=c['command']
  if name=='connect':
   if self.recovery:raise ValueError('Fresh supervised runtime required after an execution fault; reconnect cannot recover this run')
   if self.bridge:raise ValueError('Already connected; this operation never resets flight software')
   b=self.factory()
   try:
    b.wait(lambda:len(b.states)==4)
    sequences={s['step_sequence'] for s in b.states.values()}
    if len(sequences)!=1:raise ValueError('Computers do not share a step barrier')
    seq=sequences.pop();check_barrier(b.states,seq)
   except Exception:b.close();raise
   self.bridge=b;self.sequence=seq
   if seq==0 and all(s['cycles']==0 and s['command_count']==0 and s['rejected_commands']==0 for s in b.states.values()) and self.runtime_identity:
    self.replay_origin=checkpoint.capture(self);self.replay_log=[];self.replay_error=None
   else:self.replay_error='Runtime was not identified and pristine at connection'
   self._confirmed();return
  if not self.bridge:raise ValueError('Connect to cFS first')
  if self.fault and name not in ('pause','disconnect','record_stop','wire_record_stop','reset_fleet'):raise ValueError('Console faulted; pause/disconnect and investigate before reconnecting')
  if name=='reset_fleet':
   self._verify_runtime_identity()
   if not self.runtime_identity or not hasattr(self.bridge,'restart_computers'):raise ValueError('Identified restart-capable runtime required')
   if not self._pause():raise ValueError('Fleet reset requires confirmed pause')
   if self.recording and self.recording.active:self.recording.finish(self.snapshot())
   self._finish_wire()
   self._hardware_started=True;self.bridge.restart_computers();self.wire_recording=None
   self.reset_history.append(dict(previous_session=self.session_id,previous_sequence=self.sequence,recovery={k:copy.deepcopy(self.recovery.get(k)) for k in ('reason','utc','failed_request','last_complete_sequence','pause_confirmed')} if self.recovery else None))
   self.reset_history=self.reset_history[-8:]
   self.sequence=0;self.vehicle=None;self.vehicle_started_at=None;self.link=None;self.zero=None;self.attitude=None
   self.last_procedure=None;self.last_key=None;self.last_deda=None;self.last_run=None;self.last_restore=None
   self.fault=None;self.recovery=None;self.pause_uncertain=False
   self.replay_origin=checkpoint.capture(self);self.replay_log=[];self.replay_error=None
   self.session_id=str(uuid.uuid4());self._confirmed();return
  if name=='wire_record_stop':
   if not self.wire_recording:raise ValueError('No raw recording exists')
   self._hardware_started=True;self._finish_wire();return
  if name=='record_stop':
   if not self.recording:raise ValueError('No recording exists')
   self.recording.finish(self.snapshot());return
  if name=='pause':
   if not self._pause():raise ValueError('Pause could not be confirmed')
   return
  if name=='disconnect':
   if not self._pause():raise ValueError('Cannot confirm pause; console retains ownership')
   if self.recording:self.recording.finish(self.snapshot())
   self._finish_wire()
   self.replay_error='Disconnected from checkpoint runtime'
   self.bridge.close();self.bridge=None;self.confirmed_at=None
   if not self.recovery:self.vehicle=None;self.link=None;self.zero=None;self.attitude=None;self.fault=None
   return
  try:self._refresh()
  except Exception as e:raise RuntimeError(str(e)) from e
  if name=='restore_checkpoint':return self._restore_checkpoint(c)
  if name=='key':return self._key(c)
  if name=='run':return self._run(c)
  if name=='deda':return self._deda(c)
  if name=='wire_record_start':
   if self.recording_directory is None:raise ValueError('Recording storage is not configured')
   if self.wire_recording:raise ValueError('Raw capture already owned; reset fleet for a new recording')
   if self.sequence!=0:raise ValueError('Raw capture requires pristine engines')
   maximum=c.get('max_bytes',512*1024*1024);segment=c.get('segment_bytes')
   if type(maximum) is not int or not 1024<=maximum<=32*1024**3:raise ValueError('Recording budget must be 1 KiB to 32 GiB')
   if segment is not None and (type(segment) is not int or not 1024<=segment<=maximum):raise ValueError('Segment budget must fit total budget')
   self._verify_runtime_identity()
   sources=source_manifest(self.runtime_identity,definition_identities())
   self._hardware_started=True
   self.wire_recording=Capture(self.bridge,self.recording_directory,self.session_id,sources,maximum,segment_bytes=segment)
   self.replay_error='Raw capture operations are not included in deterministic replay checkpoints'
   return
  if name=='record_start':
   if self.recording_directory is None:raise ValueError('Recording storage is not configured')
   if self.recording and self.recording.active:raise ValueError('Recording already active')
   self.recording=BoundaryRecording(self.recording_directory,self.snapshot());return
  if name=='vehicle':
   if self.vehicle:raise ValueError('Vehicle already connected')
   self.vehicle=LunarEnvironment(c.get('configuration',{}));self.vehicle_started_at=self.sequence/50;return
  if name=='navigation':
   if self.link:raise ValueError('Navigation already connected')
   self._hardware_started=True;self.bridge.command('LM','navigation_enable');self.link=NavigationLink();self.zero=CduZeroLink()
   self.zero.deliver(self.bridge.states['LM']['state'],Fraction(self.sequence,50),lambda axis:self.bridge.command('AGS','ags_packet',axis,0));return
  if name=='attitude':
   if not self.vehicle or not self.link or self.attitude:raise ValueError('Connect vehicle/navigation before enabling attitude')
   if self.vehicle.steps:raise ValueError('Enable attitude before advancing connected vehicle')
   self.attitude=AttitudeCduLink();return
  if name=='separate':
   if not self.vehicle:raise ValueError('No vehicle connected')
   candidate=copy.deepcopy(self.vehicle);candidate.separate();candidate.stage_events[-1]['command_source']='cFS browser operator';self.vehicle=candidate;return
  if name=='input':
   e={k:c.get(k) for k in ('computer','action','address','value')};self._input_allowed(e);self._hardware_started=True;apply_event(self.bridge,e);return
  if name=='step':
   count=tick(c.get('seconds'))
   if not 1<=count<=500:raise ValueError('Each advance must be 0.02 to 10 seconds; repeat to continue')
   for _ in range(count):
    if self.stop.is_set():break
    self._advance()
   return
  if name=='procedure':
   p=copy.deepcopy(c.get('procedure'));end=validate(p)
   for e in p['events']:self._input_allowed({k:e[k] for k in ('computer','action','address','value')})
   checks={};events={}
   for e in p['events']:events.setdefault(tick(e['at']),[]).append(e)
   for e in p['checks']:checks.setdefault(tick(e['at']),[]).append(e)
   self.last_procedure=dict(name=p['name'],start_seconds=self.sequence/50,passed=False,cancelled=False,checks=[],events_applied=0)
   for i in range(end+1):
    if self.stop.is_set():self.last_procedure['cancelled']=True;return
    if i:self._advance()
    for e in checks.get(i,[]):
     actual=resolve(self.bridge.states[e['computer']],e['path']);ok=type(actual) is type(e['equals']) and actual==e['equals']
     self.last_procedure['checks'].append(dict(**e,actual=actual,passed=ok))
     if not ok:raise ValueError('Procedure check failed: '+str(e))
    for e in events.get(i,[]):
     self._hardware_started=True;apply_event(self.bridge,e);self.last_procedure['events_applied']+=1
   self.last_procedure['passed']=True;return
  raise ValueError('Unsupported live cFS operation')
 def command(self,c):
  if not isinstance(c,dict):raise ValueError('Command object required')
  if c.get('command')=='pause_request':return self.request_pause()
  if not isinstance(c.get('request_id'),str) or not 1<=len(c['request_id'])<=64 or type(c.get('revision')) is not int:raise ValueError('Request id and observed revision required')
  fingerprint=json.dumps(c,sort_keys=True,allow_nan=False)
  if not self.operation.acquire(False):raise ValueError('Another cFS operation is in progress')
  try:
   if self.closed:raise ValueError('Console is closed')
   if c['request_id'] in self.receipts:
    old,result=self.receipts[c['request_id']]
    if fingerprint!=old:raise ValueError('Request id reused with different content')
    return copy.deepcopy(result)
   if c['revision']!=self.revision:raise ValueError('State changed; refresh before issuing this command')
   if c.get('session_id')!=self.session_id:raise ValueError('Console session changed; refresh before issuing this command')
   self.revision+=1;self.busy=True;self.stop.clear();self._hardware_started=False;self._active_request=copy.deepcopy(c);self._publish();started=self.sequence
   try:
    self._execute(c);ok=True;error=None
   except Exception as e:
    # Inputs/transport can fail after partial application; never assume rollback.
    if self._hardware_started or not isinstance(e,(ValueError,KeyError,TypeError)):self._fail(e)
    ok=False;error=str(e)
   finally:self.busy=False;self._publish()
   self._active_start_sequence=started
   try:self._remember_replay(c,ok)
   except Exception as replay_error:self.replay_error=str(replay_error)
   self.total_operations+=1
   with self.guard:self.journal.append(dict(request=copy.deepcopy(c),ok=ok,error=error,start_sequence=started,end_sequence=self.sequence,utc=datetime.now(timezone.utc).isoformat()))
   if self.recovery:self._save_recovery()
   self._active_request=None
   self._publish();result=dict(ok=ok,error=error,state=self.snapshot());self.receipts[c['request_id']]=(fingerprint,copy.deepcopy(result))
   if len(self.receipts)>128:self.receipts.popitem(last=False)
   return result
  finally:self.operation.release()
 def _verify_runtime_identity(self):
  if self.identity_check is not None and self.identity_check()!=self.runtime_identity:
   raise ValueError('Installed runtime or controller files changed; start a fresh identified service')
 def checkpoint(self):
  if not self.operation.acquire(False):raise ValueError('Wait for the current operation before saving a checkpoint')
  try:
   if not self.bridge or self.fault or self.replay_error:raise ValueError(self.replay_error or 'Healthy connected runtime required')
   self._verify_runtime_identity()
   try:self._refresh()
   except Exception as error:self._fail(error);raise
   return checkpoint.make(self.runtime_identity,self.replay_origin,self.replay_log,checkpoint.capture(self))
  except Exception as error:
   if not isinstance(error,(ValueError,TypeError)):self._fail(error)
   raise
  finally:self.operation.release()
 def _restore_checkpoint(self,c):
  self._verify_runtime_identity()
  body=checkpoint.validate(c.get('checkpoint'),self.runtime_identity)
  if self.replay_error or self.replay_origin is None or self.replay_log or self.sequence!=0:
   raise ValueError('Restore requires a pristine identified runtime; start a fresh supervised service')
  if checkpoint.capture(self)!=body['origin']:
   raise ValueError('Fresh runtime does not match checkpoint origin')
  self.last_restore=dict(status='replaying',completed_operations=0,total_operations=len(body['operations']))
  self._publish()
  try:
   for row in body['operations']:
    if self.stop.is_set():raise RuntimeError('Checkpoint replay cancelled; fresh runtime required')
    self._hardware_started=True
    self._execute(copy.deepcopy(row['command']))
    if self.stop.is_set() or checkpoint.digest(checkpoint.capture(self))!=row['state_hash']:
     raise RuntimeError('Checkpoint replay diverged or was interrupted')
    self.last_restore['completed_operations']+=1;self._publish()
   if checkpoint.capture(self)!=body['expected']:raise RuntimeError('Checkpoint final state differs')
   self.replay_log=copy.deepcopy(body['operations']);self.last_restore['status']='verified'
  except Exception:
   self.last_restore['status']='failed';self.replay_error='Checkpoint replay failed';raise
 def _remember_replay(self,c,ok):
  name=c['command']
  if self.replay_origin is None or self.replay_error:return
  if self.fault:
   self.replay_error='Faulted execution cannot create a checkpoint';return
  if name not in checkpoint.REPLAY_COMMANDS:return
  if not ok:
   return
  cancelled=(name=='run' and self.last_run['status']!='completed' or
             name=='key' and not self.last_key['complete'] or
             name=='deda' and not self.last_deda['complete'] or
             name=='procedure' and not self.last_procedure['passed'] or
             name=='step' and self.sequence!=self._active_start_sequence+tick(c['seconds']))
  if cancelled:
   self.replay_error='Interrupted operation cannot create a replay checkpoint';return
  if len(self.replay_log)>=checkpoint.MAX_OPERATIONS:
   self.replay_error='Checkpoint operation limit exceeded';return
  clean={k:copy.deepcopy(v) for k,v in c.items() if k not in ('request_id','session_id','revision')}
  self.replay_log.append(dict(command=clean,state_hash=checkpoint.digest(checkpoint.capture(self))))
 def export(self):
  with self.guard:return dict(state=self.snapshot(),journal=copy.deepcopy(list(self.journal)),journal_truncated=self.total_operations>len(self.journal),restorable_checkpoint=False)
 def close(self):
  self.stop.set()
  with self.operation:
   self._pause()
   if self.recording:
    try:self.recording.finish(self.snapshot())
    except Exception as e:self.fault='Recording could not be finalized: '+str(e)
   try:self._finish_wire()
   except Exception as e:self.fault='Raw recording could not be finalized: '+str(e)
   if self.bridge:self.bridge.close();self.bridge=None
   self.closed=True;self._publish()
