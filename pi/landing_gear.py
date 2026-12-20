"""Compliant spherical-ground contacts; caller supplies uncalibrated gear data."""
import copy,math
from reference_frames import vector,rotate,inverse
from rigid_body import cross

class LandingGear:
 def __init__(self,config):
  keys={'feet_body_m','stiffness_n_m','damping_n_s_m','friction_coefficient','friction_transition_m_s','maximum_stroke_m','surface_rotation_rad_s','owner','provenance'}
  if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Complete landing gear configuration required')
  if config['owner'] not in ('retained','attached_stage'):raise ValueError('Landing gear owner required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Landing gear provenance required')
  feet=config['feet_body_m']
  if not isinstance(feet,list) or not 1<=len(feet)<=16:raise ValueError('One to sixteen contact feet required')
  self.feet=[vector(x,3,'Foot location') for x in feet]
  if any(not 0<math.hypot(*x)<=20 for x in self.feet):raise ValueError('Foot location outside vehicle envelope')
  for k in ('stiffness_n_m','damping_n_s_m','friction_coefficient','friction_transition_m_s','maximum_stroke_m'):
   if type(config[k]) not in (int,float) or not math.isfinite(config[k]) or config[k]<0:raise ValueError('Finite nonnegative contact properties required')
  if not config['stiffness_n_m'] or not config['friction_transition_m_s'] or not 0<config['maximum_stroke_m']<=10 or config['friction_coefficient']>2:raise ValueError('Invalid contact response')
  self.rotation=vector(config['surface_rotation_rad_s'],3,'Ground rotation')
  if math.hypot(*self.rotation)>1:raise ValueError('Ground rotation outside bench limits')
  self.config=copy.deepcopy(config);self.attached=True;self.last=None
 def relocate(self,offset):
  offset=vector(offset,3,'Retained COM offset')
  self.feet=[[a-b for a,b in zip(foot,offset)] for foot in self.feet]
  self.last=None
 def forces(self,position,velocity,attitude,rate,radius,dt,mass,terrain=None,elapsed=0):
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<=0 for x in (radius,dt,mass)):raise ValueError('Positive finite contact radius, interval and mass required')
  position=vector(position,3,'Contact position');velocity=vector(velocity,3,'Contact velocity');rate=vector(rate,3,'Contact angular rate')
  c=self.config;n=len(self.feet)
  if not self.attached:return dict(force_body_n=[0.,0.,0.],torque_body_nm=[0.,0.,0.],contacts=[])
  if dt*math.sqrt(n*c['stiffness_n_m']/mass)>.25 or dt*n*c['damping_n_s_m']/mass>.5:raise ValueError('Contact stiffness requires a smaller integration slice')
  force=[0.,0.,0.];torque=[0.,0.,0.];contacts=[]
  for foot in self.feet:
   arm=rotate(attitude,foot);point=[a+b for a,b in zip(position,arm)];r=math.hypot(*point)
   if not r:raise ValueError('Contact point at sphere center')
   surface=terrain.contact(point,elapsed) if terrain else None
   penetration=max(0.,-surface['clearance_m'] if surface else radius-r)
   if penetration>c['maximum_stroke_m']:raise ValueError('Landing gear stroke exceeded; structural impact is not modeled')
   normal=surface['normal'] if surface else [x/r for x in point]
   spin=rotate(attitude,cross(rate,foot));ground=surface['velocity_m_s'] if surface else cross(self.rotation,point)
   relative=[velocity[i]+spin[i]-ground[i] for i in range(3)]
   vn=sum(a*b for a,b in zip(relative,normal))
   load=max(0.,c['stiffness_n_m']*penetration-c['damping_n_s_m']*vn) if penetration else 0.
   tangent=[relative[i]-vn*normal[i] for i in range(3)];speed=math.hypot(*tangent)
   drag=c['friction_coefficient']*load/max(c['friction_transition_m_s'],speed)
   inertial=[load*normal[i]-drag*tangent[i] for i in range(3)]
   body=rotate(inverse(attitude),inertial);moment=cross(foot,body)
   force=[a+b for a,b in zip(force,body)];torque=[a+b for a,b in zip(torque,moment)]
   contacts.append(dict(penetration_m=penetration,normal_force_n=load,normal_velocity_m_s=vn,tangential_speed_m_s=speed))
  result=dict(force_body_n=force,torque_body_nm=torque,contacts=contacts)
  if not all(math.isfinite(x) for x in force+torque):raise ValueError('Non-finite contact force')
  self.last=copy.deepcopy(result);return result
 def snapshot(self):
  return dict(attached=self.attached,feet_body_m=copy.deepcopy(self.feet),last=copy.deepcopy(self.last),configuration=copy.deepcopy(self.config),flight_calibration_verified=False,model='spring-damper feet with regularized Coulomb friction on rotating sphere; no crushing or terrain')
