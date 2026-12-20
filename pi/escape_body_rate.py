"""Explicit, signed aerodynamic rate derivatives; no flight qualification.

A measured Cmq+Cmalphadot sum does not determine its two terms separately.
The configured split and transfer to yaw/lower Mach remain engineering estimates.
"""
import copy,math
from reference_frames import rotate
from rigid_body import cross
class BodyRateResponse:
 def __init__(self,c):
  required={'area_m2','diameter_m','rows','incidence_fraction','yaw_axisymmetric','provenance'}
  if not isinstance(c,dict) or set(c)!=required:raise ValueError('Complete body-rate configuration required')
  for k in ('area_m2','diameter_m'):
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive aerodynamic reference required')
  f=c['incidence_fraction']
  if type(f) not in (int,float) or not math.isfinite(f) or not 0<=f<=1:raise ValueError('Explicit bounded derivative split required')
  if type(c['yaw_axisymmetric']) is not bool:raise ValueError('Explicit yaw approximation required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Provenance required')
  rows=c['rows']
  if not isinstance(rows,list) or len(rows)<2 or any(not isinstance(row,list) or len(row)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in row) for row in rows):raise ValueError('Finite rate table required')
  if rows[0][0]!=0 or rows[-1][0]!=180 or any(a[0]>=b[0] for a,b in zip(rows,rows[1:])):raise ValueError('Ordered 0..180 rate table required')
  self.config=copy.deepcopy(c);self.previous=None;self.last=None
 def wrench(self,body,atmosphere):
  rho,flow=atmosphere.air_state(body.position,body.velocity);speed=math.hypot(*flow);q=body.rigid.attitude;inv=[q[0],-q[1],-q[2],-q[3]];local=rotate(inv,flow);wind_rate=[0.,0.,0.]
  if self.previous is not None and speed>=1.:
   oldtime,old=self.previous;elapsed=body.seconds-oldtime;old_speed=math.hypot(*old)
   if old_speed>=1. and 0<elapsed<=.02000001:
    a=[x/old_speed for x in old];b=[x/speed for x in flow];axis=cross(a,b);length=math.hypot(*axis)
    if length>1e-15:
     angle=math.atan2(length,max(-1.,min(1.,sum(x*y for x,y in zip(a,b)))));wind_rate=rotate(inv,[x*angle/(length*elapsed) for x in axis])
  self.previous=(body.seconds,flow[:]);alpha=math.degrees(math.atan2(math.hypot(local[1],local[2]),local[0]));coef=0.
  for a,b in zip(self.config['rows'],self.config['rows'][1:]):
   if a[0]<=alpha<=b[0]:coef=a[1]+(alpha-a[0])/(b[0]-a[0])*(b[1]-a[1]);break
  # q*S*d * d/(2V) has a continuous zero-speed limit rho*V*S*d^2/4.
  scale=.25*rho*speed*self.config['area_m2']*self.config['diameter_m']**2
  effective=[x-self.config['incidence_fraction']*y for x,y in zip(body.rigid.rate,wind_rate)]
  torque=[0.,scale*coef*effective[1],scale*coef*effective[2] if self.config['yaw_axisymmetric'] else 0.]
  self.last=dict(seconds=body.seconds,alpha_deg=alpha,coefficient_sum=coef,airspeed_m_s=speed,wind_rate_body_rad_s=wind_rate,effective_rate_rad_s=effective,torque_body_nm=torque,rotational_power_w=sum(x*y for x,y in zip(torque,body.rigid.rate)),source_mach=.5,flight_calibrated=False)
  return torque
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),last=copy.deepcopy(self.last),flight_calibrated=False)
