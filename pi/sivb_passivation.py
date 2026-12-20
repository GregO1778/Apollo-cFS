"""Finite unburned S-IVB passivation discharge with actual nozzle impulse.

Source057/116 enable/disable,003/052 mainstage open/on-off,025/064 helium
control on/off. Spring closure, regulated gas use, liquid discharge rates and
exhaust velocities are explicit engineering estimates, not a J-2 flight model.
No combustion is credited; residual liquid leaves its actual tank inventory.
"""
import copy,math
from reference_frames import vector
COMMANDS={0o57:('enabled',True),0o116:('enabled',False),0o3:('mainstage_open',True),0o52:('mainstage_open',False),0o25:('helium_open',True),0o64:('helium_open',False)}
class SivbPassivation:
 def __init__(self,c):
  numeric={'helium_kg','helium_flow_kg_s','fuel_flow_kg_s','oxidizer_flow_kg_s','fuel_exhaust_m_s','oxidizer_exhaust_m_s','valve_tau_s','maximum_engine_fraction'}
  if not isinstance(c,dict) or set(c)!=numeric|{'powered','failed_contacts','stuck_open','location_body_m','direction_body','provenance'}:raise ValueError('Complete physical passivation definition required')
  for n in numeric:
   x=c[n]
   if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite passivation parameter required')
  if c['maximum_engine_fraction']>=1 or any(type(c[n]) is not bool for n in ('powered','stuck_open')):raise ValueError('Explicit passivation operating envelope required')
  if not isinstance(c['failed_contacts'],list) or any(x not in ('enabled','mainstage_open','helium_open') for x in c['failed_contacts']) or len(set(c['failed_contacts']))!=len(c['failed_contacts']):raise ValueError('Unique passivation contact faults required')
  vector(c['location_body_m'],3,'Passivation mount');d=vector(c['direction_body'],3,'Passivation reaction direction')
  if abs(math.hypot(*d)-1)>1e-12:raise ValueError('Unit passivation reaction direction required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Passivation provenance required')
  self.config=copy.deepcopy(c);self.contacts=dict(enabled=False,mainstage_open=False,helium_open=False);self.seconds=0.;self.helium=c['helium_kg'];self.helium_vented=0.;self.fuel_vented=0.;self.oxidizer_vented=0.;self.impulse=0.;self.position=1. if c['stuck_open'] else 0.;self.events=[]
 def actual(self,n):return self.config['powered'] and self.contacts[n] and n not in self.config['failed_contacts']
 @property
 def start_allowed(self):return not self.actual('enabled') and self.position<=1e-3
 def command(self,address,seconds):
  if type(address) is not int or address not in COMMANDS:return False
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact passivation selector epoch required')
  n,v=COMMANDS[address]
  if self.config['powered']:self.contacts[n]=v
  self.events.append(dict(seconds=seconds,address=address,contact=n,level=self.contacts[n]));return True
 def advance(self,seconds,fuel,oxidizer,engine_fraction):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Bounded passivation epoch required')
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (fuel,oxidizer,engine_fraction)) or engine_fraction>1:raise ValueError('Physical passivation inventories and engine state required')
  c=self.config;dt=seconds-self.seconds;position=self.position
  # The control-gas valve consumes a finite regulated supply even if the
  # propellant-drain enable is absent. Gas exhaust is balanced by estimate.
  gas=min(self.helium,c['helium_flow_kg_s']*dt) if self.actual('helium_open') else 0.
  gas_time=gas/c['helium_flow_kg_s']
  target=self.actual('enabled') and self.actual('mainstage_open') and self.actual('helium_open') and engine_fraction<=c['maximum_engine_fraction']
  def segment(pos,t,goal):
   decay=math.exp(-t/c['valve_tau_s']);area=goal*t+(pos-goal)*c['valve_tau_s']*(-math.expm1(-t/c['valve_tau_s']))
   return goal+(pos-goal)*decay,max(0.,min(t,area))
  if c['stuck_open']:area=dt;position=1.
  elif target:
   position,area=segment(position,gas_time,1.);position,tail=segment(position,dt-gas_time,0.);area+=tail
  else:position,area=segment(position,dt,0.)
  # A stuck-open physical valve can discharge without authorization; do not
  # hide the failure by reapplying an ideal enable gate downstream.
  f=min(fuel,c['fuel_flow_kg_s']*area);o=min(oxidizer,c['oxidizer_flow_kg_s']*area)
  impulse=f*c['fuel_exhaust_m_s']+o*c['oxidizer_exhaust_m_s']
  values=(self.impulse+impulse,self.fuel_vented+f,self.oxidizer_vented+o,self.helium_vented+gas,position)
  if not all(math.isfinite(x) and x>=0 for x in values):raise ValueError('Passivation response overflow')
  self.impulse,self.fuel_vented,self.oxidizer_vented,self.helium_vented,self.position=values;self.helium-=gas;self.seconds=seconds
  return dict(fuel_kg=f,oxidizer_kg=o,helium_kg=gas,impulse_ns=impulse)
 def snapshot(self):return dict(seconds=self.seconds,contacts=dict(self.contacts),actual={n:self.actual(n) for n in self.contacts},position=self.position,helium_kg=self.helium,helium_vented_kg=self.helium_vented,fuel_vented_kg=self.fuel_vented,oxidizer_vented_kg=self.oxidizer_vented,impulse_ns=self.impulse,start_allowed=self.start_allowed,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False,limitations=['Estimated regulated gas and unburned liquid discharge; no nozzle flashing model','Caller exhaust velocities and reaction mount; balanced control-gas vent','Finite spring valve closure; fail-open drain remains physical without enable'])
