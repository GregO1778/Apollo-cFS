"""Cycle-timed original LM outputs into a physical vehicle model.

Inputs are applied at bounded simulation boundaries. Output transitions inside
that boundary are integrated at their original CPU cycle, including RCS edges
and individual DPS counter pulses. No flight memory is written.
"""
import copy,math
from reference_frames import gimbal_angles
from imu_fine_torquer import ImuFineTorquer

CHANNELS={5:'channel5',6:'channel6',0o11:'channel11',0o12:'channel12'}

def propagate_outputs(model,state,frames,start,end,hz,*,ags_ports=None):
 if type(start) is not int or type(end) is not int or end<=start or not math.isfinite(float(hz)) or hz<=0 or end-start>math.ceil(.02*float(hz)):
  raise ValueError('Positive vehicle boundary of at most 20 ms required')
 # A rational 20 ms clock boundary alternates floor/ceiling cycle counts.
 previous=start
 torquer=getattr(model,'imu_fine_torquer',None)
 servo=getattr(model,'imu_coarse_servo',None)
 for frame in frames:
  if not isinstance(frame,dict) or type(frame.get('cycle')) is not int or not previous<=frame['cycle']<=end:
   raise ValueError('Ordered output cycles inside vehicle boundary required')
  if type(frame.get('address')) is not int or type(frame.get('value')) is not int:
   raise ValueError('Integer wire channel and value required')
  if frame['address'] in CHANNELS and not 0<=frame['value']<=0o77777:raise ValueError('Invalid LM output word')
  if frame['address']==0o255 and frame['value'] not in (0o15,0o16,0o17):raise ValueError('Invalid throttle edge')
  if torquer is not None and frame['address']==0o177:ImuFineTorquer.decode(frame['value'])
  if frame['address'] in (0o174,0o175,0o176):
   if servo is None and frame['value'] not in (0,0o77777):raise ValueError('Coarse alignment requires a coarse servo model before flight coupling')
   if servo is not None:copy.deepcopy(servo).consume(frame['address'],frame['value'])
  previous=frame['cycle']
 current=copy.deepcopy(state);cursor=start;pipa=[0,0,0];asa=[0,0,0]
 gyro=[0,0,0]
 if ags_ports is not None:
  current['ags_ports']=list(ags_ports)
 if servo is not None:servo.consume(0o12,current['channel12'])
 engine=getattr(model,'descent_engine',None)
 if engine is not None and engine.baseline is None:
  values=tuple(current.get('throttle',{}).get(k) for k in ('positive','negative','zero'))
  if any(type(v) is not int or v<0 for v in values):raise ValueError('Initial throttle counter baseline required')
  engine.baseline=values
 def integrate(until):
  nonlocal cursor
  duration=(until-cursor)/float(hz)
  # Preserve the complete CPU interval while respecting the plant's 20 ms bound.
  segments=max(1,math.ceil(duration/.02))
  if duration>0:
   for _ in range(segments):
    signals=model.step(duration/segments,0o777777 if ags_ports is None else ags_ports[16],current)
    if ags_ports is not None:
     for axis,count in enumerate(signals['asa_gyro']):gyro[axis]+=count
    for name,totals in (('pipa',pipa),('asa',asa)):
     for axis,n in enumerate(signals[name]):totals[axis]+=n
  cursor=until
 for frame in frames:
  channel=frame['address']
  if channel not in CHANNELS and channel!=0o255 and not (torquer is not None and channel==0o177) and not (servo is not None and channel in (0o174,0o175,0o176)):continue
  integrate(frame['cycle'])
  if servo is not None and channel in (0o174,0o175,0o176):
   model.imu_coarse_servo.consume(channel,frame['value'])
  elif channel==0o177:
   # Staging/ephemeris integration commits a replacement plant state. Resolve
   # the active actuator after that step; a cached instance loses pending pulses.
   model.stable=model.imu_fine_torquer.apply(model.stable,frame['value'])
  elif channel==0o255:
   current['throttle'][{0o15:'positive',0o16:'negative',0o17:'zero'}[frame['value']]]+=1
  else:
   current[CHANNELS[channel]]=frame['value']
   if channel==0o12 and servo is not None:model.imu_coarse_servo.consume(channel,frame['value'])
 integrate(end)
 return dict(pipa=pipa,asa=asa,output_state=current,**({'asa_gyro':gyro} if ags_ports is not None else {}))

class PhysicalLmCoupling:
 def __init__(self,computer,model,advance=None,step_seconds=.005,*,backup=None):
  if type(step_seconds) not in (int,float) or not math.isfinite(step_seconds) or not .0001<=step_seconds<=.02:raise ValueError('Physical coupling step must be 0.1 to 20 ms')
  self.backup=backup
  self.zero_recovery=False;self.recovery_start=None;self.zero_events=[]
  if backup is not None and (model.asa_gyro is None or model.ags_atca is None or model.engine_control!='selected'):
   raise ValueError('Backup requires ASA gyro, ATCA and selectable authority')
  self.step_seconds=step_seconds
  if computer.program!='Luminary210':raise ValueError('Original LM program required')
  if not getattr(computer,'wire_capture_enabled',False):raise ValueError('Enable output capture before original-engine execution')
  state=computer.status()
  angles=gimbal_angles(model.attitude,model.stable)
  counts=[math.trunc(angle/(2*math.pi/32768)) for angle in angles]
  if state['channel12']&0o20:raise ValueError('Complete CDU zeroing before physical coupling')
  if state['sensors']['cdu']!=[n%32768 for n in counts]:raise ValueError('Physical attitude and original CDU counters must agree before coupling')
  self.computer=computer;self.model=model;self.advance_engine=advance or computer.advance
  self.counts=counts;self.boundaries=0;self.output_edges=0;self.last_frame=None
 def advance(self,seconds,ceil_boundary=False):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0:raise ValueError('Nonnegative finite duration required')
  remaining=seconds;c=self.computer
  while remaining>1e-9:
   dt=min(remaining,self.step_seconds);before=c.status();start=c.lib.cpu_cycles()
   for sample in self.model.radar_samples():
    if c.lib.cpu_radar(sample['selection'],sample['word'],int(sample['good']),int(sample['high_scale'])):raise ValueError('Radar delivery rejected')
   self.advance_engine(dt,ceil_boundary=ceil_boundary);end=c.lib.cpu_cycles()
   frames=c.command(dict(command='wire_drain'))['frames']
   zero=before['channel12']&0o20 or any(f['address']==0o12 and f['value']&0o20 for f in frames)
   if zero:
    if not self.zero_recovery or self.backup is None:
     raise ValueError('CDU zero command during physical flight; stop and realign before resuming')
    if self.recovery_start is None:
     self.zero_events.append(dict(asserted_cycle=end))
     self.recovery_start=end
    self.counts=[0,0,0]
   ags=self.backup.status() if self.backup is not None else None
   signals=propagate_outputs(self.model,before,frames,start,end,c.hz,ags_ports=ags['ports'] if ags is not None else None)
   if ags is not None:
    deliver_backup(self.backup,ags,self.model,signals,(end-start)/float(c.hz))
   for axis,pulses in enumerate(signals['pipa']):
    if getattr(c,'batch_pipa',False) is True and pulses:
     while pulses:
      chunk=max(-1000,min(1000,pulses))
      c.bridge.command('LM','pipa_batch',0o37+axis,chunk)
      pulses-=chunk
    for _ in range(abs(pulses)):
     if c.lib.cpu_pulse(0o37+axis,0 if pulses>0 else 2):raise ValueError('PIPA delivery rejected')
   # CPU pulses are queued. Compare the preceding batch only after the
   # computer has executed a complete boundary, before feeding this one.
   caught_up=True
   if self.recovery_start is not None and not zero:
    observed=c.status()['sensors']['cdu']
    expected=[x%32768 for x in self.counts]
    if observed!=expected:
     raise ValueError(f'CDU recovery mismatch {observed} expected {expected}')
   if self.recovery_start is not None and (end-self.recovery_start)/float(c.hz)>20:
    raise ValueError('CDU reacquisition timeout')
   for axis,angle in enumerate(gimbal_angles(self.model.attitude,self.model.stable)):
    if zero:continue
    target=math.trunc(angle/(2*math.pi/32768));delta=(target-self.counts[axis]+16384)%32768-16384
    limit=math.ceil(6400*(end-start)/float(c.hz))
    if self.recovery_start is not None:
     limit=min(64,limit)
     if delta:caught_up=False
    if abs(delta)>limit:
     if self.recovery_start is None:raise ValueError('Physical CDU source exceeds fast hardware rate')
     delta=max(-limit,min(delta,limit));caught_up=False
    for _ in range(abs(delta)):
     if c.lib.cpu_pulse(0o32+axis,0o21 if delta>0 else 0o23):raise ValueError('CDU delivery rejected')
    if delta and self.backup is not None:
     if self.backup.lib.cpu_port_packet((1,0,2)[axis],delta&0o777777):
      raise ValueError('Backup CDU pulse rejected')
    self.counts[axis]+=delta
   if self.recovery_start is not None and not zero and caught_up:
    self.zero_events[-1]['reacquired_cycle']=end
    self.recovery_start=None
   if frames:self.last_frame=copy.deepcopy(frames[-1])
   self.boundaries+=1;self.output_edges+=len(frames);remaining-=dt


def deliver_backup(computer,ags,model,signals,seconds):
 from ags_ces_contacts import feedback
 gyro=signals['asa_gyro']
 if len(gyro)!=3 or any(type(x) is not int or not 0<=x<4096 for x in gyro):
  raise ValueError('Invalid ASA gyro interval')
 prior=ags['input_ports'][4]
 value=feedback(prior,signals['output_state'],model.engine,model.propulsion_detached,model.ags_atca.mode,None)
 for channel,count in zip((0o14,0o15,0o16),signals['asa']):
  if count and computer.lib.cpu_port_packet(channel,count&0o777777):raise ValueError('ASA acceleration rejected')
 for channel,count in zip((0o13,0o11,0o12),gyro):
  if computer.lib.cpu_port_packet(channel,count):raise ValueError('ASA rate rejected')
 if value!=prior and computer.lib.cpu_input(4,value):raise ValueError('CES feedback rejected')
 computer.advance(seconds)
