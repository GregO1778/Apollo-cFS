"""Artemis SPS incremental DAC commands and configured gimbal servo response.

TVCDAPS gives 85.41 arcsec/count and uses 054 (pitch), 053 (yaw).
yaAGC transports them on 0172/0171. P40 S40.6 selects TVC via 012/02200.
Servo constants, installation signs and initial conditions are explicit data.
"""
import copy,math
from saturn_fcc import RateLimitedActuator,duration

RAD_PER_COUNT=math.radians(85.41/3600.)

class SpsTvc:
 def __init__(self,config):
  keys={'pitch_actuator','yaw_actuator','signs','initial_counts','provenance'}
  if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Complete SPS TVC configuration required')
  signs=config['signs'];counts=config['initial_counts']
  if not isinstance(signs,list) or len(signs)!=2 or any(type(x) is not int or x not in (-1,1) for x in signs):raise ValueError('Explicit pitch/yaw installation signs required')
  if not isinstance(counts,list) or len(counts)!=2 or any(type(x) is not int or abs(x)>16383 for x in counts):raise ValueError('Bounded initial DAC counts required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('TVC provenance required')
  self.config=copy.deepcopy(config);self.actuators=[RateLimitedActuator(config[n+'_actuator']) for n in ('pitch','yaw')]
  self.counts=counts[:];self.channel12=0;self.seconds=0.;self.pulses=[0,0]
 def consume(self,address,value):
  if type(address) is not int or type(value) is not int or not 0<=value<=0o77777:raise ValueError('Valid AGC TVC output required')
  if address==0o12:
   self.channel12=value
   if value&1 or not value&2:self.counts=[0,0]
  elif address in (0o172,0o171) and self.channel12&3==2:
   i=0 if address==0o172 else 1
   delta=-(value^0o77777) if value&0o40000 else value
   count=self.counts[i]+delta
   if abs(count)>16383:raise ValueError('TVC error counter outside supported envelope')
   self.counts[i]=count;self.pulses[i]+=abs(delta)
 @property
 def selected(self):return self.channel12&0o2203==0o2202
 def step(self,dt,authority):
  dt=duration(dt)
  if type(authority) is not bool:raise ValueError('Explicit TVC control authority required')
  if authority and self.selected:
   target=[x*s*RAD_PER_COUNT for x,s in zip(self.counts,self.config['signs'])]
   # Midpoint direction for this short integration slice; full servo state
   # advances through both halves, including rate and travel limits.
   middle=[a.step(dt/2,t) for a,t in zip(self.actuators,target)]
   for a,t in zip(self.actuators,target):a.step(dt/2,t)
  else:middle=[a.angle for a in self.actuators] # unpowered servo holds position
  self.seconds+=dt;return middle
 def snapshot(self):
  return dict(seconds=self.seconds,error_counts=self.counts[:],pulses=self.pulses[:],angles_rad=[a.angle for a in self.actuators],channel12=self.channel12,selected=self.selected,rad_per_count=RAD_PER_COUNT,configuration=copy.deepcopy(self.config),flight_calibration_verified=False)
