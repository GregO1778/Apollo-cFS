"""Sampled Luminary channel 5/6 jet actuators with supplied physical geometry.

Source: Luminary210 INPUT_OUTPUT_CHANNEL_BIT_DESCRIPTIONS, p.56;
FRESH_START_AND_RESTART writes zero to both channels to turn jets off.
Jet numbering/mounts and response parameters are deliberately not inferred.
"""
import copy,math
from reference_frames import vector
from rigid_body import cross

G0=9.80665

def number(value,name,low,high):
 if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:raise ValueError('Invalid '+name)
 return float(value)

class RcsActuators:
 def __init__(self,config):
  if not isinstance(config,dict) or not {'fuel_kg','enabled','jets','provenance'}<=set(config) or set(config)-{'fuel_kg','enabled','jets','provenance','timing'}:raise ValueError('Complete RCS definition required')
  if type(config['enabled']) is not bool or not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('RCS enable and provenance required')
  self.fuel=number(config['fuel_kg'],'RCS fuel',0,2000);self.enabled=config['enabled'];self.provenance=config['provenance']
  if not isinstance(config['jets'],list) or not 1<=len(config['jets'])<=16:raise ValueError('One to sixteen supplied jets required')
  self.jets=[];wires=set();names=set()
  for raw in config['jets']:
   required={'name','channel','bit','direction_body','location_body_m','thrust_n','isp_s','time_constant_s'}
   if not isinstance(raw,dict) or not required<=set(raw) or set(raw)-required-{'crew_disable_bit','secondary_force_body_n','secondary_torque_body_nm'}:raise ValueError('Complete jet definition required')
   c=copy.deepcopy(raw)
   if 'crew_disable_bit' in c:
    if type(c['crew_disable_bit']) is not int or not 1<=c['crew_disable_bit']<=8:raise ValueError('Crew disable contact must be channel 32 bit 1..8')
    c['crew_disabled']=None # Unknown until a validated input sample arrives.
   if not isinstance(c['name'],str) or not c['name'].strip() or c['name'] in names:raise ValueError('Unique jet name required')
   if type(c['channel']) is not int or c['channel'] not in (5,6) or type(c['bit']) is not int or not 1<=c['bit']<=8:raise ValueError('RCS output must be channel 5/6 bit 1..8')
   wire=(c['channel'],c['bit'])
   if wire in wires:raise ValueError('Duplicate jet wire')
   wires.add(wire);names.add(c['name'])
   c['direction_body']=vector(c['direction_body'],3,'Jet force direction')
   if abs(math.hypot(*c['direction_body'])-1)>1e-10:raise ValueError('Unit jet force direction required')
   c['location_body_m']=vector(c['location_body_m'],3,'Jet location')
   if math.hypot(*c['location_body_m'])>20:raise ValueError('Jet location outside bench envelope')
   c['thrust_n']=number(c['thrust_n'],'jet thrust',0.001,10000)
   c['isp_s']=number(c['isp_s'],'jet specific impulse',1,1000)
   c['time_constant_s']=number(c['time_constant_s'],'valve time constant',0,10)
   c['secondary_force_body_n']=vector(c.get('secondary_force_body_n',[0,0,0]),3,'Secondary force')
   c['secondary_torque_body_nm']=vector(c.get('secondary_torque_body_nm',[0,0,0]),3,'Secondary torque about COM')
   c.update(level=0.,commanded=False,impulse_n_s=0.)
   self.jets.append(c)
  self.last_force=[0.,0.,0.];self.last_torque=[0.,0.,0.];self.burned=0.
  self.requires_crew_contacts=any('crew_disable_bit' in c for c in self.jets)
  self.timing=config.get('timing');self.seconds=0.;self.pending=[];self.electrical=[False]*len(self.jets)
  self.on_since=[None]*len(self.jets);self.valves=[False]*len(self.jets);self.firings=0;self.ignition_burned=0.
  if self.timing is not None:
   keys={'on_delay_s','off_delay_s','minimum_pulse_s','ignition_propellant_kg','provenance'}
   if not isinstance(self.timing,dict) or set(self.timing)!=keys:raise ValueError('Complete RCS timing definition required')
   if not isinstance(self.timing['provenance'],str) or not self.timing['provenance'].strip():raise ValueError('RCS timing provenance required')
   for key in keys-{'provenance'}:number(self.timing[key],key,0,1)
   if self.timing['minimum_pulse_s']<=max(0,self.timing['on_delay_s']-self.timing['off_delay_s']):raise ValueError('Minimum pulse must allow positive thrust duration')
   if any(c['time_constant_s'] for c in self.jets):raise ValueError('Choose delayed-step or first-order RCS response')
 def _step(self,dt,channel5,channel6,selected,channel32=None):
  number(dt,'RCS time slice',0.,.020000001)
  if dt<=0:raise ValueError('Positive RCS time slice required')
  if type(selected) is not bool:raise ValueError('Explicit PGNS ownership required')
  for word in (channel5,channel6):
   if type(word) is not int or not 0<=word<=0o77777:raise ValueError('Invalid RCS output word')
  if self.requires_crew_contacts and (type(channel32) is not int or not 0<=channel32<=0o77777):raise ValueError('Updated channel 32 telemetry required for RCS crew contacts')
  requested=[];levels=[];commands=[]
  for c in self.jets:
   disabled='crew_disable_bit' in c and not bool(channel32 & (1<<(c['crew_disable_bit']-1)))
   if 'crew_disable_bit' in c:c['crew_disabled']=disabled
   active=self.enabled and selected and self.fuel>0 and not disabled
   command=active and bool((channel5 if c['channel']==5 else channel6)&(1<<(c['bit']-1)))
   target=float(command);tau=c['time_constant_s'];start=c['level'] if active else 0.
   # Supplied crew-contact wiring uses the same ideal hard isolation as
   # ownership/power loss. This is not a reconstructed physical valve circuit.
   # No electrical ownership/power means hard isolation. Ordinary command
   # release uses the supplied first-order valve closing response.
   decay=math.exp(-dt/tau) if tau else 0.
   end=target+(start-target)*decay
   average=target+(start-target)*tau*(-math.expm1(-dt/tau))/dt if tau else target
   requested.append(max(0.,average)*c['thrust_n']*dt);levels.append(end);commands.append(command)
  demand=sum(j/(c['isp_s']*G0) for j,c in zip(requested,self.jets))
  fraction=min(1.,self.fuel/demand) if demand else 1.
  burned=min(self.fuel,demand);force=[0.,0.,0.];torque=[0.,0.,0.]
  for c,impulse,level,command in zip(self.jets,requested,levels,commands):
   impulse*=fraction;level_average=impulse/(dt*c['thrust_n'])
   primary=[x*impulse/dt for x in c['direction_body']]
   f=[a+level_average*b for a,b in zip(primary,c['secondary_force_body_n'])]
   t=[a+level_average*b for a,b in zip(cross(c['location_body_m'],primary),c['secondary_torque_body_nm'])]
   force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
   c['level']=level if self.fuel>burned else 0.;c['commanded']=command;c['impulse_n_s']+=impulse
  self.fuel-=burned;self.burned+=burned;self.last_force=force;self.last_torque=torque
  return dict(force_body_n=force,torque_body_nm=torque,burned_kg=burned)
 def step(self,dt,channel5,channel6,selected,channel32=None):
  if self.timing is None:return self._step(dt,channel5,channel6,selected,channel32)
  import heapq
  number(dt,'RCS time slice',1e-9,.020000001)
  if type(selected) is not bool:raise ValueError('Explicit PGNS ownership required')
  for word in (channel5,channel6):
   if type(word) is not int or not 0<=word<=0o77777:raise ValueError('Invalid RCS output word')
  if self.requires_crew_contacts and (type(channel32) is not int or not 0<=channel32<=0o77777):raise ValueError('Updated channel 32 telemetry required for RCS crew contacts')
  commands=[]
  for i,c in enumerate(self.jets):
   active=self.enabled and selected and self.fuel>0 and not ('crew_disable_bit' in c and not channel32&(1<<(c['crew_disable_bit']-1)))
   command=active and bool((channel5 if c['channel']==5 else channel6)&(1<<(c['bit']-1)))
   # Validate every falling edge before mutating any actuator.
   if active and self.electrical[i] and not command and self.seconds-self.on_since[i]<self.timing['minimum_pulse_s']-1e-10:
    raise ValueError('RCS electrical pulse shorter than supported calibrated minimum')
   commands.append((active,command))
  for i,(active,command) in enumerate(commands):
   if not active:
    self.pending=[e for e in self.pending if e[1]!=i];heapq.heapify(self.pending)
    self.valves[i]=False;self.on_since[i]=None
   elif command!=self.electrical[i]:
    if command:self.on_since[i]=self.seconds
    delay=self.timing['on_delay_s' if command else 'off_delay_s']
    heapq.heappush(self.pending,(self.seconds+delay,i,command))
   self.electrical[i]=command
  start=self.seconds;end=start+dt;force=[0.,0.,0.];torque=[0.,0.,0.];burned_before=self.burned
  def integrate(until):
   duration=until-self.seconds
   if duration>1e-12:
    words=[0,0]
    for j,c in enumerate(self.jets):
     if self.valves[j]:words[c['channel']-5]|=1<<(c['bit']-1)
    result=self._step(duration,*words,selected,channel32)
    for k in range(3):
     force[k]+=result['force_body_n'][k]*duration;torque[k]+=result['torque_body_nm'][k]*duration
   self.seconds=until
  while self.pending and self.pending[0][0]<=end:
   at,i,on=heapq.heappop(self.pending);integrate(max(self.seconds,at))
   if on and not self.valves[i] and self.fuel>0:
    penalty=min(self.fuel,self.timing['ignition_propellant_kg'])
    self.fuel-=penalty;self.burned+=penalty;self.ignition_burned+=penalty;self.firings+=1
   self.valves[i]=on and self.fuel>0
  integrate(end)
  self.last_force=[v/dt for v in force];self.last_torque=[v/dt for v in torque]
  return dict(force_body_n=self.last_force[:],torque_body_nm=self.last_torque[:],burned_kg=self.burned-burned_before)
 def relocate(self,retained_com_offset):
  offset=vector(retained_com_offset,3,'COM relocation')
  for c in self.jets:
   c['location_body_m']=[a-b for a,b in zip(c['location_body_m'],offset)]
   c['secondary_torque_body_nm']=[a-b for a,b in zip(c['secondary_torque_body_nm'],cross(offset,c['secondary_force_body_n']))]
 def snapshot(self):return dict(fuel_kg=self.fuel,burned_kg=self.burned,enabled=self.enabled,force_body_n=self.last_force[:],torque_body_nm=self.last_torque[:],jets=copy.deepcopy(self.jets),provenance=self.provenance,flight_calibration_verified=False,delivery='delayed step response at supplied electrical boundaries' if self.timing else 'sampled channel 5/6 levels, not electrical edge timing',timing=copy.deepcopy(self.timing),firings=self.firings,ignition_burned_kg=self.ignition_burned)
