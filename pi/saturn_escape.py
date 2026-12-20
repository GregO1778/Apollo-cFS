"""Estimated downstream EDS abort power, physical release and finite escape burn.

No recovered Apollo relay or motor calibration is implied. The original IU
rate distributor owns the request. This model is optional and requires an
explicit CM mass split and the still-attached launch escape tower.
"""
import copy,math
from cm_pyro_power import CmPyroPower
class SaturnEscape:
 def __init__(self,c):
  required={'cm_mass_kg','motor_fuel_kg','mass_flow_kg_s','exhaust_m_s','motor_failed','circuits','response','provenance'}
  if not isinstance(c,dict) or set(c)-{'pitch_motor','canard','tower_jettison','recovery','motor_installation','automatic_sequence','mass_properties','body_aerodynamics','thrust_profile','body_rate_response','integration_step_s','whole_vehicle_deployed'}!=required:raise ValueError('Complete escape model required')
  for key in ('cm_mass_kg','motor_fuel_kg','mass_flow_kg_s','exhaust_m_s'):
   if type(c[key]) not in (int,float) or not math.isfinite(c[key]) or c[key]<=0:raise ValueError('Positive finite escape parameters required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Escape estimate provenance required')
  if type(c['motor_failed']) is not bool:raise ValueError('Explicit escape motor failure state required')
  if 'body_aerodynamics' in c:
   from escape_body_aero import validate
   validate(c['body_aerodynamics'])
  from escape_thrust_profile import ThrustProfile
  self.motor_profile=ThrustProfile(c['thrust_profile']) if 'thrust_profile' in c else None
  self.body_rate=None
  if 'body_rate_response' in c:
   from escape_body_rate import BodyRateResponse
   self.body_rate=BodyRateResponse(c['body_rate_response'])
  h=c.get('integration_step_s',.02)
  if type(h) not in (int,float) or not math.isfinite(h) or not .00001<=h<=.02:raise ValueError('Explicit integration step must be 0.01..20 ms')
  self.integration_step=h
  from escape_deployed_vehicle import DeployedVehicle
  self.deployed_vehicle=DeployedVehicle(c['whole_vehicle_deployed']) if 'whole_vehicle_deployed' in c else None
  self.motor_elapsed=0.
  from escape_mass_properties import EscapeMassProperties
  self.mass_properties=EscapeMassProperties(c['mass_properties']) if 'mass_properties' in c else None
  if self.mass_properties and 'tower_jettison' not in c:raise ValueError('Mass reconstruction requires tower geometry')
  self.installation=None
  if 'motor_installation' in c:
   from reference_frames import vector
   installation=c['motor_installation']
   if not isinstance(installation,dict) or set(installation)!={'direction_body','lever_body_m','provenance'}:raise ValueError('Complete escape motor installation required')
   direction=vector(installation['direction_body'],3,'Escape motor direction');lever=vector(installation['lever_body_m'],3,'Escape motor lever')
   if abs(math.hypot(*direction)-1)>1e-12 or math.hypot(*lever)>20:raise ValueError('Unit escape thrust direction and bounded lever required')
   if not isinstance(installation['provenance'],str) or not installation['provenance'].strip():raise ValueError('Escape installation provenance required')
   self.installation=copy.deepcopy(installation)
  from abort_sequence import AbortSequence
  self.sequence=AbortSequence(c['automatic_sequence']) if 'automatic_sequence' in c else None
  if self.sequence:
   j=c.get('tower_jettison',{})
   if 'canard' not in c or not j or j.get('simulated_crew_delay_s') is not None or 'simulated_crew_qualification' in j:raise ValueError('Automatic abort needs dedicated canard/tower ownership')
   if c['canard']['delay_s']!=self.sequence.config['canard_delay_s']:raise ValueError('Consistent explicit canard timing required')
  from escape_recovery import EscapeRecovery
  self.recovery=EscapeRecovery(c['recovery']) if 'recovery' in c else None
  if self.recovery and 'tower_jettison' not in c:raise ValueError('Recovery requires physical tower jettison')
  from escape_pitch_motor import EscapePitchMotor
  from escape_tower_jettison import EscapeTowerJettison
  self.jettison=EscapeTowerJettison(c['tower_jettison']) if 'tower_jettison' in c else None
  from escape_canard import EscapeCanard
  self.canard=EscapeCanard(c['canard'],automatic=self.sequence is None) if 'canard' in c else None
  self.pitch=EscapePitchMotor(c['pitch_motor']) if 'pitch_motor' in c else None
  self.config=copy.deepcopy(c);self.power=CmPyroPower(c['circuits'],c['response']);self.seconds=0.;self.requested=False;self.released=False;self.release_seconds=None;self.fuel=c['motor_fuel_kg'];self.burned=0.;self.impulse=0.;self.events=[]
 def advance(self,seconds,abort_contact,tower_attached):
  if type(abort_contact) is not bool or type(tower_attached) is not bool:raise ValueError('Physical EDS and tower contacts required')
  self.power.advance(seconds);self.seconds=seconds
  if self.jettison:self.jettison.advance(seconds,self.release_seconds,self.burnout())
  if abort_contact and tower_attached and not self.requested:
   self.requested=True
   for channel in (1,2):self.power.command(channel,seconds)
   self.events.append(dict(seconds=seconds,event='eds_escape_request'))
  if self.sequence:self.sequence.advance(seconds,self.requested)
  new_release=False
  if self.requested and tower_attached and not self.released and any(c['fired_at'] is not None for c in self.power.channels.values()):
   self.released=True;self.release_seconds=seconds;self.events.append(dict(seconds=seconds,event='cm_tower_release'));new_release=True
  if self.sequence and self.released:
   if self.sequence.outputs['canard'] and self.canard.trigger_at is None:self.canard.queue_abort_contact(seconds)
   if self.sequence.outputs['tower'] and self.burnout() and not self.jettison.requested:self.jettison.command(seconds,'automatic_abort')
  return new_release
 def burnout(self):return (self.config['motor_failed'] or self.fuel<=1e-12) and (self.pitch is None or not self.pitch.config['armed'] or self.pitch.config['failed'] or self.pitch.elapsed>=self.pitch.config['duration_s'])
 def next_event(self):
  if self.sequence:
   due=list(self.power.deadlines().values()) if not self.released else []
   due.append(self.sequence.next_event())
   if self.jettison:due.append(self.jettison.next_event(self.seconds,self.release_seconds))
   return min((x for x in due if x is not None and x>self.seconds+1e-12),default=None)
  if not self.released:return min(self.power.deadlines().values(),default=None)
  return self.jettison.next_event(self.seconds,self.release_seconds) if self.jettison else None
 def step_body(self,body,dt,atmosphere=None):
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Bounded escape motor slice required')
  # Subdivide physical loads without moving the caller's command/release clock.
  # Recompute forces, moments, moving COM and atmosphere at each substep.
  # Duration comes from subtracting absolute clocks; allow their rounding
  # uncertainty at an integer subdivision boundary, not a fixed ratio epsilon.
  ratio=dt/self.integration_step;nearest=round(ratio)
  tolerance=8*math.ulp(max(abs(body.seconds),dt))
  count=max(1,nearest if abs(dt-nearest*self.integration_step)<=tolerance else math.ceil(ratio));h=dt/count
  for _ in range(count):
   if body.impact is not None:break
   self._step_body(body,h,atmosphere)
 def _step_body(self,body,dt,atmosphere=None):
  if not self.released or body.name!='CM_ESCAPE':raise ValueError('Actual released escape body required')
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Bounded escape motor slice required')
  if body.impact is not None:return
  if self.mass_properties and self.mass_properties.reference is None:
   expected={'main':self.fuel,'pitch':self.pitch.config['fuel_kg'] if self.pitch else 0.}
   if any(expected[k]!=g['initial_mass_kg'] for k,g in self.mass_properties.config['grains'].items()):raise ValueError('Grain inventory differs from actual motors')
   self.mass_properties.initialize(body.mass,body.rigid.inertia)
   self.mass_cm_center=[-((body.mass-self.config['cm_mass_kg'])/body.mass)*x for x in self.jettison.config['separation_body_m']]
  pitch_before=self.pitch.config['fuel_kg']-self.pitch.burned if self.pitch else 0.
  fuel=0. if self.config['motor_failed'] else min(self.fuel,self.config['mass_flow_kg_s']*dt);impulse=fuel*self.config['exhaust_m_s']
  if self.motor_profile and not self.config['motor_failed']:
   burn=self.motor_profile.impulse(self.motor_elapsed,dt);ve=self.motor_profile.total/self.config['motor_fuel_kg'];fuel=min(self.fuel,burn/ve);impulse=fuel*ve
   if self.motor_elapsed+dt>=self.motor_profile.duration:fuel=self.fuel;impulse=fuel*ve
  self.motor_elapsed+=dt
  pitch_fuel,side_force,torque=self.pitch.step(dt) if self.pitch else (0.,[0.,0.,0.],[0.,0.,0.])
  if self.canard:
   if self.canard.config.get('pitch_table',{}).get('combined_body_stiffness',False):
    aero=self.config['body_aerodynamics'];lo,hi=aero['rows'][-2:];span=math.radians(hi[0]-lo[0]);cn=(lo[1]-hi[1])/span;cm=(lo[3]-hi[3])/span
    if 'pitch_moment_rows' in aero:
     points=aero['pitch_moment_rows'];left=max((r for r in points if r[0]<180),key=lambda r:r[0]);right=min((r for r in points if r[0]>180),key=lambda r:r[0]);cm=(left[1]-right[1])/math.radians(right[0]-left[0])
    shift=self.mass_properties.current['center_body_m'] if self.mass_properties else [0.,0.,0.]
    rho,v=atmosphere.air_state(body.position,body.velocity)
    self.canard.combined_body_pitch_stiffness=.5*rho*sum(x*x for x in v)*aero['reference_area_m2']*(aero['reference_diameter_m']*cm+(aero['reference_arm_body_m'][0]-shift[0])*cn)
   f,t=self.canard.wrench(body,dt,self.release_seconds,atmosphere)
   fraction=0. if self.canard.deployed_at is None else max(0.,min(1.,(body.seconds+dt-max(body.seconds,self.canard.deployed_at))/dt))
   if not self.deployed_vehicle:side_force=[x+y for x,y in zip(side_force,f)];torque=[x+y for x,y in zip(torque,t)]
  else:fraction=0.
  if 'body_aerodynamics' in self.config:
   from escape_body_aero import wrench
   shift=self.mass_properties.current['center_body_m'] if self.mass_properties else [0.,0.,0.]
   f,t,self.body_aero_last=wrench(body,atmosphere,self.config['body_aerodynamics'],shift)
   weight=1.-fraction if self.deployed_vehicle else 1.
   side_force=[x+weight*y for x,y in zip(side_force,f)];torque=[x+weight*y for x,y in zip(torque,t)]
  if self.deployed_vehicle:
   shift=self.mass_properties.current['center_body_m'] if self.mass_properties else [0.,0.,0.]
   f,t=self.deployed_vehicle.wrench(body,atmosphere,shift,self.canard.config['surfaces'])
   side_force=[x+fraction*y for x,y in zip(side_force,f)];torque=[x+fraction*y for x,y in zip(torque,t)]
   if fraction:self.body_aero_last=self.deployed_vehicle.last
  if self.body_rate:
   weight=1.-fraction if self.deployed_vehicle else 1.
   torque=[x+weight*y for x,y in zip(torque,self.body_rate.wrench(body,atmosphere))]
  total_fuel=fuel+pitch_fuel
  if total_fuel>=body.mass:raise ValueError('Escape fuel exceeds actual body mass')
  # Uniformly distributed spent propellant is an explicit inertia estimate.
  old_mass=body.mass;delta=[0.,0.,0.]
  if self.mass_properties and total_fuel:
   delta=self.mass_properties.apply(body,dict(main=self.fuel-fuel/2,pitch=max(0.,pitch_before-pitch_fuel/2)))
  else:body.mass-=total_fuel/2
  if self.installation is None:
   force=[impulse/dt+side_force[0],side_force[1],side_force[2]]
   if self.mass_properties:
    from rigid_body import cross
    torque=[x-y for x,y in zip(torque,cross(self.mass_properties.current['center_body_m'],[impulse/dt,0.,0.]))]
  else:
   from rigid_body import cross
   main=[impulse/dt*x for x in self.installation['direction_body']]
   force=[a+b for a,b in zip(main,side_force)];torque=[a+b for a,b in zip(torque,cross(self.installation['lever_body_m'],main))]
  if self.mass_properties:
   from rigid_body import cross
   torque=[x-y for x,y in zip(torque,cross(delta,force))]
  body.step(dt,force,torque)
  if self.mass_properties and total_fuel:
   if body.impact is not None and total_fuel:raise ValueError('Powered contact requires partial-burn integration')
   self.mass_properties.apply(body,dict(main=max(0.,self.fuel-fuel),pitch=max(0.,pitch_before-pitch_fuel)))
   shift=self.mass_properties.current['center_body_m']
   if self.canard and 'pitch_table' in self.canard.config:self.canard.config['pitch_table']['balance_arm_body_m']=[x-y for x,y in zip(self.config['canard']['pitch_table']['balance_arm_body_m'],shift)]
   if self.installation:self.installation['lever_body_m']=[x-y for x,y in zip(self.config['motor_installation']['lever_body_m'],shift)]
   if self.pitch:self.pitch.config['lever_body_m']=[x-y for x,y in zip(self.config['pitch_motor']['lever_body_m'],shift)]
   if self.canard:
    for current,original in zip(self.canard.config['surfaces'],self.config['canard']['surfaces']):current['lever_body_m']=[x-y for x,y in zip(original['lever_body_m'],shift)]
   self.jettison.config['application_point_body_m']=[x-y for x,y in zip(self.config['tower_jettison']['application_point_body_m'],shift)]
   self.jettison.config['separation_body_m']=[body.mass/(body.mass-self.config['cm_mass_kg'])*(x-y) for x,y in zip(shift,self.mass_cm_center)]
  else:body.mass-=total_fuel/2
  if total_fuel and not self.mass_properties:
   from rigid_body import tensor
   body.rigid.inertia,body.rigid.factor=tensor([[x*body.mass/old_mass for x in row] for row in body.rigid.inertia])
  self.fuel-=fuel;self.burned+=fuel;self.impulse+=impulse
 def snapshot(self):return dict(**({'body_rate_response':self.body_rate.snapshot()} if self.body_rate else {}),**({'motor_profile_elapsed_s':self.motor_elapsed,'motor_profile_total_impulse_ns':self.motor_profile.total} if self.motor_profile else {}),**({'body_aerodynamics':getattr(self,'body_aero_last',None)} if 'body_aerodynamics' in self.config else {}),**({'mass_properties':self.mass_properties.snapshot()} if self.mass_properties else {}),**({'automatic_sequence':self.sequence.snapshot()} if self.sequence else {}),**({'recovery':self.recovery.snapshot()} if self.recovery else {}),**({'tower_jettison':self.jettison.snapshot()} if self.jettison else {}),**({'canard':self.canard.snapshot()} if self.canard else {}),**({'pitch_motor':self.pitch.snapshot()} if self.pitch else {}),seconds=self.seconds,configuration=copy.deepcopy(self.config),power=self.power.snapshot(),requested=self.requested,released=self.released,release_seconds=self.release_seconds,fuel_kg=self.fuel,burned_kg=self.burned,impulse_n_s=self.impulse,events=copy.deepcopy(self.events),flight_calibrated=False,crew_abort_recovery_validated=False,limitations=['Finite main and pitch grains, estimated placement and intrinsic tensors' if self.mass_properties else 'Configured fixed thrust vector and uniformly distributed propellant inertia' if self.installation else 'Estimated fixed axial motor and uniformly distributed propellant inertia', 'Estimated recovery connected; no historical escape qualification' if self.recovery else 'No complete escape-to-parachute recovery' if self.jettison else 'Canard loads estimated; no later tower jettison or escape-to-parachute recovery' if self.canard else 'No canard, later tower jettison or escape-to-parachute recovery' if self.pitch else 'No tower pitch motor, canard, later tower jettison or escape-to-parachute recovery'])
