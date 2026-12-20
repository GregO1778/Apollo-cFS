"""Explicit estimated abort recovery attached to the actual tower-free CM.

Deployment delays are measured from actual tower separation, not entry barostats.
Uses the existing canopy model; no historical abort or water-response qualification.
"""
import copy,math
from cm_earth_landing import EarthLanding
from cm_pyro_power import CmPyroPower
from reference_frames import inverse,rotate
from rigid_body import tensor

def capsule_drag(velocity, density, area):
 """Effective drag area in square metres. Applied at the CM mass centre."""
 if (len(velocity)!=3 or any(type(v) not in (float,int) or not math.isfinite(v) for v in velocity)
     or any(type(v) not in (float,int) or not math.isfinite(v) or v<0 for v in (density,area))):
  raise ValueError('Finite flow and nonnegative density and drag area required')
 return [-.5*density*area*math.hypot(*velocity)*x for x in velocity]

class EscapeRecovery:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)-{'capsule_drag_area_m2'}!={'landing','deployments','provenance'}:raise ValueError('Complete abort recovery configuration required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit abort recovery timing provenance required')
  if 'barostat' in c['landing']:raise ValueError('Abort recovery uses explicit deployment timing, not entry barostats')
  self.drag_area=c.get('capsule_drag_area_m2',0.)
  capsule_drag([0.,0.,0.],0.,self.drag_area)
  self.landing=EarthLanding(c['landing']);self.power={};previous=-1.
  if set(c['deployments'])!={'cover','drogue','main'}:raise ValueError('All abort recovery deployment stages required')
  for stage in ('cover','drogue','main'):
   row=c['deployments'][stage]
   if set(row)!={'delay_s','circuits','response'} or type(row['delay_s']) not in (int,float) or not math.isfinite(row['delay_s']) or row['delay_s']<=previous:raise ValueError('Strictly ordered nonnegative deployment delays required')
   previous=row['delay_s'];self.power[stage]=CmPyroPower(row['circuits'],row['response'])
  self.config=copy.deepcopy(c);self.requests=set();self.releases=[];self.started=None
 def set_power(self,stage,circuit,powered,seconds):
  if stage not in self.power:raise ValueError('Unknown recovery deployment circuit')
  trial=copy.deepcopy(self.power[stage]);trial.advance(seconds);trial.set_power(circuit,powered,seconds);self.power[stage]=trial
 def step_body(self,body,dt,atmosphere,tower_seconds):
  if body.name!='CM_ABORT' or body.rigid is None or atmosphere is None:raise ValueError('Actual tower-free CM and atmosphere required')
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Bounded recovery slice required')
  if type(tower_seconds) not in (int,float) or not math.isfinite(tower_seconds) or not 0<=tower_seconds<=body.seconds+1e-9:raise ValueError('Actual prior tower release epoch required')
  if body.impact is not None:return
  if self.started is None:self.started=body.seconds
  start=body.seconds
  for stage,prior in (('cover',None),('drogue','cover'),('main','drogue')):
   power=self.power[stage];power.advance(max(start,power.seconds))
   if start>=tower_seconds+self.config['deployments'][stage]['delay_s']-1e-12 and stage not in self.requests:
    for circuit in (1,2):power.command(circuit,power.seconds)
    self.requests.add(stage)
   if any(x['fired_at'] is not None for x in power.channels.values()) and (prior is None or getattr(self.landing,prior) is not None):
    mass=self.landing.command(stage,start)
    if mass:
     if mass>=body.mass:raise ValueError('Recovery release exceeds actual CM inventory')
     old=body.mass;ratio=mass/old
     self.releases.append(dict(stage=stage,seconds=start,mass_kg=mass,position_m=body.position[:],velocity_m_s=body.velocity[:],linear_momentum_kg_m_s=[mass*x for x in body.velocity],angular_momentum_body_kg_m2_s=[ratio*sum(row[j]*body.rigid.rate[j] for j in range(3)) for row in body.rigid.inertia],inertia_basis='Uniform released-mass fraction at COM; explicit estimate'))
     body.mass-=mass;body.rigid.inertia,body.rigid.factor=tensor([[x*(1-ratio) for x in row] for row in body.rigid.inertia])
  self.landing.advance(start,body.surface.height(body.position),False)
  rho,relative=atmosphere.air_state(body.position,body.velocity)
  loads=self.landing.forces(relative,rho,body.rigid.attitude,body.rigid.rate,body.rigid.inertia)
  force=loads['force_inertial_n']
  if self.drag_area:
   force=[x+y for x,y in zip(force,capsule_drag(relative,rho,self.drag_area))]
  body.step(dt,rotate(inverse(body.rigid.attitude),force),loads['torque_body_nm'])
  if body.impact is not None:self.landing.contact(body.seconds,body.position,body.velocity,body.rigid.attitude,body.rigid.rate,atmosphere.omega,body.mass)
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),started_seconds=self.started,requests=sorted(self.requests),power={k:v.snapshot() for k,v in self.power.items()},released_mass_ledger=copy.deepcopy(self.releases),landing=self.landing.snapshot(),historical_abort_validated=False,body_drag_modeled=self.drag_area>0,limitation='Estimated timed abort deployment and lumped canopy mechanics; COM mass-release estimate, no canopy structural or water-response qualification')

