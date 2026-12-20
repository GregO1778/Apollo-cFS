"""Explicit engineering simulated-crew decision, not an Apollo automatic relay.

Qualifies heat-shield-forward air-relative attitude and low total angular rate
for an uninterrupted interval. Missing samples do not count as stable time.
"""
import copy,math
from reference_frames import vector,quaternion,rotate

class EscapeTurnaround:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)!={'maximum_angle_deg','maximum_rate_rad_s','hold_s','minimum_airspeed_m_s','provenance'}:raise ValueError('Complete explicit simulated-crew qualification required')
  for k in ('maximum_angle_deg','maximum_rate_rad_s','hold_s','minimum_airspeed_m_s'):
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive finite qualification limits required')
  if c['maximum_angle_deg']>=90 or c['hold_s']>120:raise ValueError('Bounded heat-shield-forward qualification required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Engineering decision provenance required')
  self.config=copy.deepcopy(c);self.last=None;self.stable_since=None;self.qualified_at=None;self.observations=[]
 def observe(self,seconds,attitude,rate,air_velocity,*,burnout,canard_deployed):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.last is not None and seconds<=self.last:raise ValueError('Strictly increasing finite observation time required')
  if type(burnout) is not bool or type(canard_deployed) is not bool:raise ValueError('Physical motor/canard state required')
  q=quaternion(attitude);w=vector(rate,3,'Body rate');v=vector(air_velocity,3,'Air-relative velocity');speed=math.hypot(*v);angular=math.hypot(*w)
  axis=rotate(q,[-1.,0.,0.]);angle=math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(axis,v))/speed)))) if speed else None
  good=burnout and canard_deployed and speed>=self.config['minimum_airspeed_m_s'] and angle is not None and angle<=self.config['maximum_angle_deg'] and angular<=self.config['maximum_rate_rad_s']
  gap=self.last is not None and seconds-self.last>.020000001
  if not good:self.stable_since=None
  elif self.stable_since is None or gap:self.stable_since=seconds
  ready=good and seconds-self.stable_since+1e-12>=self.config['hold_s']
  if ready and self.qualified_at is None:self.qualified_at=seconds
  self.last=seconds
  self.observations.append(dict(seconds=seconds,body_to_inertial=q,body_rate_rad_s=w,air_velocity_m_s=v,airspeed_m_s=speed,angle_deg=angle,rate_rad_s=angular,burnout=burnout,canard_deployed=canard_deployed,stable_since_s=self.stable_since,qualified=ready))
  return ready
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),qualified_at=self.qualified_at,observations=copy.deepcopy(self.observations),historical_qualification=False,decision_owner='simulated_crew')
