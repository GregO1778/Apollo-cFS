"""Source-commanded finite S-IVB repressurization/burner engineering model.

Separate ambient/cryo gas inventories and finite burner propellant feed the
existing shared tank states. Numeric flow, heat, valve, regulator and circuit
parameters are caller estimates, not historical calibration. GFP076's 'GYRO'
label conflicts with repeated 'CRYO OFF'; repeated cryogenic-mode identity is
used. 101 releases the ambient-close inhibit; it is not an OPEN command.
"""
import copy,math
COMMANDS={0o101:('ambient_close',False),0o1:('ambient_mode',False),0o76:('ambient_mode',True),
 0o175:('fuel_open',True),0o173:('fuel_open',False),0o133:('fuel_close',True),0o44:('fuel_close',False),
 0o107:('lox_open',True),0o47:('lox_open',False),0o4:('lox_close',True),0o24:('lox_close',False),
 0o154:('exciter',True),0o27:('exciter',False),0o147:('automatic',True),0o127:('automatic',False),
 0o17:('lh2_repress',True),0o5:('lh2_repress',False),0o142:('lox_repress',True),0o141:('lox_repress',False)}
CONTACTS={v[0] for v in COMMANDS.values()}
class SivbRepressurization:
 def __init__(self,c):
  numbers={'ambient_gas_kg','cryo_gas_kg','gas_constant_j_kg_k','ambient_temperature_k','cold_temperature_k','initial_temperature_k','heat_capacity_j_k','heat_loss_w_k','fuel_flow_kg_s','mixture_ratio','fuel_heat_j_kg','heat_efficiency','maximum_temperature_k','valve_tau_s','gas_flow_kg_s','lh2_target_pa','lox_target_pa'}
  if not isinstance(c,dict) or set(c)!=numbers|{'powered','failed_contacts','initial_ambient_mode','initial_ambient_closed','provenance'}:raise ValueError('Complete finite repressurization definition required')
  for k in numbers:
   v=c[k]
   if type(v) not in (int,float) or not math.isfinite(v) or v<=0:raise ValueError('Positive finite repressurization parameter required: '+k)
  if c['heat_efficiency']>1 or not c['cold_temperature_k']<=c['initial_temperature_k']<=c['maximum_temperature_k']:raise ValueError('Invalid burner thermal envelope')
  if any(type(c[k]) is not bool for k in ('powered','initial_ambient_mode','initial_ambient_closed')):raise ValueError('Explicit repressurization supplies and modes required')
  if not isinstance(c['failed_contacts'],list) or any(x not in CONTACTS for x in c['failed_contacts']) or len(set(c['failed_contacts']))!=len(c['failed_contacts']):raise ValueError('Unique known repressurization contact failures required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Repressurization provenance required')
  self.config=copy.deepcopy(c);self.contacts=dict.fromkeys(CONTACTS,False);self.contacts.update(ambient_mode=c['initial_ambient_mode'],ambient_close=c['initial_ambient_closed'])
  self.bottles=dict(ambient=c['ambient_gas_kg'],cryo=c['cryo_gas_kg']);self.initial_gas=sum(self.bottles.values());self.transferred=0.;self.burned=0.;self.heat_j=0.;self.temperature=c['initial_temperature_k'];self.seconds=0.;self.flame=False;self.tripped=False
  if not math.isfinite(self.initial_gas):raise ValueError('Repressurization inventory overflow')
  self.positions=dict(fuel=0.,lox=0.);self.targets=dict(fuel=0.,lox=0.);self.events=[]
 def actual(self,n):return self.config['powered'] and self.contacts[n] and n not in self.config['failed_contacts']
 def command(self,address,seconds):
  if type(address) is not int or address not in COMMANDS:return False
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact repressurization selector boundary required')
  n,v=COMMANDS[address]
  if self.config['powered']:self.contacts[n]=v
  for tank in ('fuel','lox'):
   if n not in (tank+'_open',tank+'_close'):continue
   if self.actual(tank+'_close'):self.targets[tank]=0.
   elif self.actual(tank+'_open'):self.targets[tank]=1.
  # Explicit manual disarm clears the auto-cutoff latch, but never commands
  # an ignition or a valve reopening by itself.
  if n=='automatic' and not v and self.config['powered']:self.tripped=False
  self.events.append(dict(seconds=seconds,address=address,contact=n,level=self.contacts[n]));return True
 def advance(self,seconds,fuel,oxidizer,lh2,lox):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Bounded monotone repressurization time required')
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (fuel,oxidizer)):raise ValueError('Finite burner propellant inventories required')
  if abs(lox.seconds-seconds)>1e-8 or abs(lh2.seconds-self.seconds)>1e-8:raise ValueError('Shared tank boundary mismatch')
  if lox.config['gas_constant_j_kg_k']!=self.config['gas_constant_j_kg_k']:raise ValueError('LOX pressurant species mismatch')
  candidate=copy.deepcopy(self);h=copy.deepcopy(lh2);l=copy.deepcopy(lox)
  result=candidate._advance(seconds,fuel,oxidizer,h,l)
  self.__dict__.update(candidate.__dict__);lh2.__dict__.update(h.__dict__);lox.__dict__.update(l.__dict__)
  return result
 def _advance(self,seconds,fuel,oxidizer,lh2,lox):
  c=self.config;dt=seconds-self.seconds
  if not c['powered']:self.contacts['exciter']=False
  if self.actual('automatic') and lh2.pressure>=c['lh2_target_pa'] and lox.pressure>=c['lox_target_pa']:self.tripped=True
  if self.tripped:self.targets=dict(fuel=0.,lox=0.)
  for n in self.positions:
   if c['powered']:self.positions[n]=self.targets[n]+(self.positions[n]-self.targets[n])*math.exp(-dt/c['valve_tau_s'])
  supplied=c['powered'] and not self.tripped and min(self.positions.values())>1e-6 and fuel>0 and oxidizer>0
  self.flame=bool(supplied and (self.flame or self.actual('exciter')))
  draw=min(fuel,oxidizer/c['mixture_ratio'],c['fuel_flow_kg_s']*dt*min(self.positions.values())) if self.flame else 0.
  ox=draw*c['mixture_ratio'];heat=draw*c['fuel_heat_j_kg']*c['heat_efficiency']
  # Constant mean burner power over the slice, exact first-order heat loss.
  decay=math.exp(-c['heat_loss_w_k']*dt/c['heat_capacity_j_k'])
  target=c['cold_temperature_k']+(heat/dt/c['heat_loss_w_k'] if dt else 0.)
  self.temperature=target+(self.temperature-target)*decay
  if not math.isfinite(self.temperature) or self.temperature>c['maximum_temperature_k']:raise ValueError('Burner heat-exchanger limit exceeded')
  self.burned+=draw+ox;self.heat_j+=heat
  mode='ambient' if self.actual('ambient_mode') else 'cryo'
  available=c['powered'] and (mode=='cryo' or not self.actual('ambient_close'))
  temp=c['ambient_temperature_k'] if mode=='ambient' else self.temperature
  # Shared source, simultaneous proportional allocation: neither tank wins an
  # arbitrary loop-order priority when the finite bottle is nearly empty.
  requests={}
  for n in ('lh2','lox'):
   if not available or not self.actual(n+'_repress'):requests[n]=0.;continue
   tank=lh2 if n=='lh2' else lox;targetp=c[n+'_target_pa'];limit=c['gas_flow_kg_s']*dt
   if tank.pressure>=targetp:requests[n]=0.;continue
   if n=='lox':requests[n]=min(limit,max(0.,(targetp*tank.volume/c['gas_constant_j_kg_k']-tank.tank*tank.temperature)/temp))
   else:
    trial=copy.deepcopy(tank);trial.add_gas(limit,c['gas_constant_j_kg_k'],temp)
    if trial.pressure<=targetp:requests[n]=limit
    else:
     low,high=0.,limit
     for _ in range(40):
      mid=(low+high)/2;trial=copy.deepcopy(tank);trial.add_gas(mid,c['gas_constant_j_kg_k'],temp)
      if trial.pressure>targetp:high=mid
      else:low=mid
     requests[n]=low
  total=sum(requests.values());scale=min(1.,self.bottles[mode]/total) if total else 0.
  moved={n:v*scale for n,v in requests.items()};total=sum(moved.values())
  lh2.add_gas(moved['lh2'],c['gas_constant_j_kg_k'],temp)
  if moved['lox']:
   lox.temperature=(lox.tank*lox.temperature+moved['lox']*temp)/(lox.tank+moved['lox']);lox.tank+=moved['lox']
  self.bottles[mode]-=total;self.transferred+=total;self.seconds=seconds
  if not all(math.isfinite(x) and x>=0 for x in (*self.bottles.values(),self.transferred,self.burned,self.heat_j,lh2.pressure,lox.pressure)):raise ValueError('Repressurization state overflow')
  return dict(fuel_kg=draw,oxidizer_kg=ox,gas_transferred_kg=total)
 def snapshot(self):return dict(seconds=self.seconds,contacts=dict(self.contacts),actual={n:self.actual(n) for n in CONTACTS},positions=dict(self.positions),targets=dict(self.targets),flame=self.flame,automatic_cutoff_latched=self.tripped,temperature_k=self.temperature,bottle_gas_kg=dict(self.bottles),transferred_gas_kg=self.transferred,burned_kg=self.burned,heat_j=self.heat_j,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False,limitations=['Constant regulator/flow limits, not recovered bottle pressure dynamics','Estimated retained burner valves, powered flame and automatic pressure cutoff','Equal specific heat mixture approximation; no tank combustion products','Balanced burner exhaust has zero resultant thrust; estimate'])
