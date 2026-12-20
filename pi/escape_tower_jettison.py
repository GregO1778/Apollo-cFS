"""Estimated powered tower removal from the actual escaped CM/tower assembly.

CM inertia and separation geometry are explicit; remaining tower inertia is
recovered from the current assembly and rejected if physically unrealizable.
No replacement trajectory, propellant refill or parachute recovery is implied.
"""
import copy,math
from cm_pyro_power import CmPyroPower
from escape_pitch_motor import EscapePitchMotor
from rigid_body import physical_inertia,parallel_axis,separate,RigidBody,tensor
from reference_frames import vector
from staging import ReleasedStage

class EscapeTowerJettison:
 def __init__(self,c):
  fields={'circuits','response','motor','cm_inertia_kg_m2','separation_body_m','application_point_body_m','retained_impulse_body_ns','simulated_crew_delay_s','provenance'}
  if not isinstance(c,dict) or set(c)-{'simulated_crew_qualification'}!=fields:raise ValueError('Complete abort tower jettison configuration required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit separation estimate provenance required')
  physical_inertia(c['cm_inertia_kg_m2'])
  for k in ('separation_body_m','application_point_body_m','retained_impulse_body_ns'):vector(c[k],3,k)
  if not 0<math.hypot(*c['separation_body_m'])<=20 or math.hypot(*c['application_point_body_m'])>20:raise ValueError('Bounded nonzero tower separation geometry required')
  d=c['simulated_crew_delay_s']
  if d is not None and (type(d) not in (int,float) or not math.isfinite(d) or d<=0):raise ValueError('Positive simulated crew delay or explicit manual operation required')
  from escape_turnaround import EscapeTurnaround
  self.qualification=EscapeTurnaround(c['simulated_crew_qualification']) if 'simulated_crew_qualification' in c else None
  if self.qualification and d is not None:raise ValueError('Choose timed or state-qualified simulated crew, not both')
  self.config=copy.deepcopy(c);self.power=CmPyroPower(c['circuits'],c['response']);self.motor=EscapePitchMotor(c['motor']);self.requested=False;self.released=False;self.record=None;self.events=[]
 def observe_turnaround(self,body,atmosphere,burnout,canard_deployed):
  if self.qualification is None or self.requested or self.released or body.impact is not None:return
  if atmosphere is None or body.name!='CM_ESCAPE':raise ValueError('Actual escaped body and atmosphere required')
  _,relative=atmosphere.air_state(body.position,body.velocity)
  # Independent substep sums can lag the relay edge by fractions of a nanosecond.
  # Use one epoch for both observation and request. Never rewind the relay.
  epoch=body.seconds
  if epoch < self.power.seconds:
   if self.power.seconds-epoch > 1e-9:raise ValueError("Stale turnaround observation")
   epoch=self.power.seconds
  if self.qualification.observe(epoch,body.rigid.attitude,body.rigid.rate,relative,burnout=burnout,canard_deployed=canard_deployed):self.command(epoch,'simulated_crew')
 def command(self,seconds,origin='crew'):
  if origin not in ('crew','simulated_crew','automatic_abort'):raise ValueError('Explicit crew abort tower command required')
  if self.released or self.requested:return
  self.power.advance(seconds)
  for circuit in (1,2):self.power.command(circuit,seconds)
  self.requested=True;self.events.append(dict(seconds=seconds,event='abort_tower_jettison_requested',origin=origin))
 def advance(self,seconds,release_seconds,burnout):
  self.power.advance(seconds)
  delay=self.config['simulated_crew_delay_s']
  if release_seconds is not None and delay is not None and seconds>=release_seconds+delay-1e-12 and burnout and not self.requested:self.command(seconds,'simulated_crew')
 def next_event(self,seconds,release_seconds):
  candidates=[x for x in self.power.deadlines().values() if x>seconds+1e-12]
  delay=self.config['simulated_crew_delay_s']
  if not self.requested and release_seconds is not None and delay is not None and release_seconds+delay>seconds+1e-12:candidates.append(release_seconds+delay)
  return min(candidates,default=None)
 def split(self,body,cm_mass,seconds):
  if self.released or not any(x['fired_at'] is not None and x['fired_at']<=seconds+1e-12 for x in self.power.channels.values()):return None
  if body.name!='CM_ESCAPE' or body.impact is not None or abs(body.seconds-seconds)>1e-8:raise ValueError('Live escaped assembly at firing epoch required')
  tower_mass=body.mass-cm_mass
  if tower_mass<=self.motor.config['fuel_kg']:raise ValueError('Jettison motor exceeds remaining tower inventory')
  c=self.config;cm_inertia=c['cm_inertia_kg_m2'];shift=parallel_axis(cm_mass*tower_mass/body.mass,c['separation_body_m'])
  tower_inertia=[[body.rigid.inertia[i][j]-cm_inertia[i][j]-shift[i][j] for j in range(3)] for i in range(3)];physical_inertia(tower_inertia)
  record=separate(cm_mass,tower_mass,cm_inertia,tower_inertia,c['separation_body_m'],c['application_point_body_m'],c['retained_impulse_body_ns'],body.position,body.velocity,body.rigid.attitude,body.rigid.rate)
  def make(name,row):
   rigid=RigidBody(row['inertia_kg_m2'],row['body_to_inertial'],row['body_rate_rad_s'])
   return ReleasedStage(name,row['mass_kg'],row['position_m'],row['velocity_m_s'],seconds,body.mu,body.radius,rigid,body.gravity,body.surface)
  cm=make('CM_ABORT',record['retained']);tower=make('ESCAPE_TOWER',record['released']);cm.steps=body.steps
  record.update(seconds=seconds,prior_body_name=body.name,prior_mass_kg=body.mass,cm_inertia_basis='Configured fixed CM inertia; residual tower tensor from actual assembly')
  body.__dict__.update(cm.__dict__);self.released=True;self.record=record;self.events.append(dict(seconds=seconds,event='abort_tower_released'));return tower
 def step_body(self,body,dt,canard=None,atmosphere=None,release_seconds=None):
  if not self.released or body.name!='ESCAPE_TOWER':raise ValueError('Actual jettisoned tower required')
  if body.impact is not None:return
  fuel,force,torque=self.motor.step(dt)
  if canard:
   f,t=canard.wrench(body,dt,release_seconds,atmosphere);force=[x+y for x,y in zip(force,f)];torque=[x+y for x,y in zip(torque,t)]
  if fuel>=body.mass:raise ValueError('Jettison motor exceeds tower mass')
  old=body.mass;body.mass-=fuel/2;body.step(dt,force,torque);body.mass-=fuel/2
  if fuel:body.rigid.inertia,body.rigid.factor=tensor([[x*body.mass/old for x in row] for row in body.rigid.inertia])
 def snapshot(self):return dict(**({'simulated_crew_qualification':self.qualification.snapshot()} if self.qualification else {}),configuration=copy.deepcopy(self.config),power=self.power.snapshot(),motor=self.motor.snapshot(),requested=self.requested,released=self.released,record=copy.deepcopy(self.record),events=copy.deepcopy(self.events),flight_calibrated=False,recovery_connected=False)
