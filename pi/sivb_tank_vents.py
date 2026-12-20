"""Finite S-IVB tank vents with explicit estimated actuator and gas dynamics.

GFP056 is labeled OPEN ON once but LATCH ON twice; use latch-on, recording the
source discrepancy. Coil OFF never reverses a mechanically retained valve.
Boost close unlatches it. Close dominates conflicting energized coils. These
mechanical policies, zero resultant vent thrust and isothermal conductance are
engineering estimates, not recovered flight calibration. LOX uses the existing
shared pressurant inventory; LH2 gas is included in configured stage dry mass.
"""
import copy,math
COMMANDS={0o146:('lh2','close',True),0o166:('lh2','close',False),
 0o126:('lh2','open',True),0o132:('lh2','open',False),0o56:('lh2','latch',True),0o122:('lh2','latch',False),
 0o73:('lox','close',True),0o33:('lox','close',False),0o114:('lox','open',True),0o165:('lox','open',False),0o62:('lox','latch',True),0o123:('lox','latch',False)}

class TankVent:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)!={'initial_open_fraction','travel_tau_s','conductance_kg_s_pa','powered','failed_coils','stuck','provenance'}:raise ValueError('Complete vent actuator required')
  for k in ('initial_open_fraction','travel_tau_s','conductance_kg_s_pa'):
   v=c[k]
   if type(v) not in (int,float) or not math.isfinite(v) or v<0 or (k!='initial_open_fraction' and v==0):raise ValueError('Finite vent response required')
  if c['initial_open_fraction']>1 or type(c['powered']) is not bool or type(c['stuck']) is not bool:raise ValueError('Valid vent position and power required')
  if not isinstance(c['failed_coils'],list) or any(x not in ('open','close','latch') for x in c['failed_coils']) or len(set(c['failed_coils']))!=len(c['failed_coils']):raise ValueError('Unique vent coil faults required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Vent estimate provenance required')
  self.config=copy.deepcopy(c);self.position=c['initial_open_fraction'];self.target=self.position;self.latched=False;self.coils=dict(open=False,close=False,latch=False)
 def command(self,coil,level):
  if not self.config['powered']:return
  self.coils[coil]=level
  active={n:v and n not in self.config['failed_coils'] for n,v in self.coils.items()}
  if active['close']:self.target=0.;self.latched=False
  elif active['open']:self.target=1.
  if active['latch'] and self.target==1. and not active['close']:self.latched=True
  if not active['open'] and not self.latched:self.target=0.
 def integral(self,dt):
  if not self.config['powered'] or self.config['stuck']:return self.position*dt
  tau=self.config['travel_tau_s'];start=self.position
  area=self.target*dt+(start-self.target)*tau*(-math.expm1(-dt/tau))
  self.position=self.target+(start-self.target)*math.exp(-dt/tau)
  return max(0.,min(dt,area))
 def snapshot(self):return dict(position=self.position,target=self.target,latched=self.latched,coils=dict(self.coils),configuration=copy.deepcopy(self.config))

class SivbTankVents:
 def __init__(self,c):
  numeric={'initial_fuel_kg','initial_lh2_gas_kg','initial_ullage_m3','liquid_density_kg_m3','temperature_k','gas_constant_j_kg_k','minimum_feed_pa','ambient_pa'}
  if not isinstance(c,dict) or set(c)-{'engine_return'}!=numeric|{'lh2','lox','provenance'}:raise ValueError('Complete tank vent definition required')
  for k in numeric:
   v=c[k]
   if type(v) not in (int,float) or not math.isfinite(v) or v<0 or (k!='ambient_pa' and v==0):raise ValueError('Finite physical vent inventory required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Tank vent estimate provenance required')
  self.returned_kg=0.
  if 'engine_return' in c:
   r=c['engine_return']
   if not isinstance(r,dict) or set(r)!={'max_kg_s','temperature_k','target_pa','provenance'} or not isinstance(r['provenance'],str) or not r['provenance'].strip() or any(type(r[k]) not in (int,float) or not math.isfinite(r[k]) or r[k]<=0 for k in ('max_kg_s','temperature_k','target_pa')):
    raise ValueError('Finite GH2 return parameters required')
  self.valves={n:TankVent(c[n]) for n in ('lh2','lox')};self.config=copy.deepcopy(c)
  self.gas=c['initial_lh2_gas_kg'];self.gas_constant=c['gas_constant_j_kg_k'];self.temperature=c['temperature_k'];self.volume=c['initial_ullage_m3'];self.fuel=c['initial_fuel_kg'];self.seconds=0.;self.vented=0.;self.events=[]
  if not math.isfinite(self.pressure) or self.pressure<=0:raise ValueError('Tank pressure overflow or underflow')
 @property
 def pressure(self):return self.gas*self.gas_constant*self.temperature/self.volume
 @property
 def feed_available(self):return self.pressure>=self.config['minimum_feed_pa']
 def engine_return(self,effective_seconds,available):
  # Transfer liquid mass into heated ullage gas. No gas source during coast.
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (effective_seconds,available)):
   raise ValueError('Invalid GH2 transfer')
  r=self.config.get('engine_return')
  if not r or self.pressure>=r['target_pa']:return 0.
  rg=self.config['gas_constant_j_kg_k']
  def pressure(m):
   return (self.gas*self.gas_constant+m*rg)*(self.gas*self.temperature+m*r['temperature_k'])/((self.gas+m)*self.volume)
  lo=0.;hi=min(available,effective_seconds*r['max_kg_s'])
  if pressure(hi)>r['target_pa']:
   for _ in range(36):
    mid=(lo+hi)*.5
    if pressure(mid)>r['target_pa']:hi=mid
    else:lo=mid
   hi=lo
  self.add_gas(hi,rg,r['temperature_k'])
  self.returned_kg+=hi
  return hi
 def add_gas(self,mass,gas_constant,temperature):
  if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in (gas_constant,temperature)) or type(mass) not in (int,float) or not math.isfinite(mass) or mass<0:raise ValueError('Finite injected gas state required')
  if mass==0:return
  total=self.gas+mass
  rg=(self.gas*self.gas_constant+mass*gas_constant)/total
  # Equal specific heat is an explicit mixture approximation; no combustion
  # products enter the tank. Pressure gas constant remains composition-aware.
  temp=(self.gas*self.temperature+mass*temperature)/total
  if not all(math.isfinite(v) and v>0 for v in (total,rg,temp,total*rg*temp/self.volume)):raise ValueError('Mixed pressurant overflow')
  self.gas=total;self.gas_constant=rg;self.temperature=temp
 def command(self,address,seconds):
  if type(address) is not int or address not in COMMANDS:return False
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact vent selector epoch required')
  tank,coil,level=COMMANDS[address];self.valves[tank].command(coil,level)
  self.events.append(dict(seconds=seconds,address=address,tank=tank,coil=coil,level=level,position=self.valves[tank].position));return True
 @staticmethod
 def removed(gas,rt,volume,ambient,conductance,area):
  equilibrium=ambient*volume/rt
  exponent=conductance*rt/volume*area
  if not all(math.isfinite(x) and x>=0 for x in (equilibrium,exponent)):raise ValueError('Vent gas response overflow')
  return max(0.,gas-equilibrium)*(-math.expm1(-exponent))
 def advance(self,seconds,fuel,lox,ambient_pa=None):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Bounded monotone vent time required')
  if type(fuel) not in (int,float) or not math.isfinite(fuel) or not 0<=fuel<=self.fuel+1e-9:raise ValueError('Monotone fuel inventory required')
  ambient=self.config['ambient_pa'] if ambient_pa is None else ambient_pa
  if type(ambient) not in (int,float) or not math.isfinite(ambient) or ambient<0:raise ValueError('Finite ambient vent pressure required')
  if abs(lox.seconds-seconds)>1e-8:raise ValueError('LOX pressure must share vent boundary')
  # Transaction: do not commit valve travel or either shared gas inventory until
  # all derived quantities pass finite checks.
  valves=copy.deepcopy(self.valves);dt=seconds-self.seconds;c=self.config
  volume=c['initial_ullage_m3']+(c['initial_fuel_kg']-fuel)/c['liquid_density_kg_m3']
  rt=self.gas_constant*self.temperature;area={n:v.integral(dt) for n,v in valves.items()}
  h=self.removed(self.gas,rt,volume,ambient,c['lh2']['conductance_kg_s_pa'],area['lh2'])
  o=self.removed(lox.tank,lox.config['gas_constant_j_kg_k']*lox.temperature,lox.volume,ambient,c['lox']['conductance_kg_s_pa'],area['lox'])
  total=self.vented+h+o
  if not math.isfinite(total) or volume<=0:raise ValueError('Vent inventory overflow')
  self.valves=valves;self.gas-=h;lox.tank-=o;self.vented=total;self.volume=volume;self.fuel=fuel;self.seconds=seconds
  return h+o
 def snapshot(self):return dict(**({'engine_return_kg':self.returned_kg} if 'engine_return' in self.config else {}),seconds=self.seconds,lh2_gas_kg=self.gas,gas_constant_j_kg_k=self.gas_constant,temperature_k=self.temperature,lh2_pressure_pa=self.pressure,lh2_ullage_m3=self.volume,feed_available=self.feed_available,vented_kg=self.vented,valves={n:v.snapshot() for n,v in self.valves.items()},events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False,limitations=['Isothermal gas conductance; no boiling or recovered tank heat transfer','Gas mass included in dry inventory; balanced vent zero resultant is an estimate','GFP056 conflicting label resolved to repeated LATCH ON identity','Unpowered actuator holds position; explicit engineering estimate'])
