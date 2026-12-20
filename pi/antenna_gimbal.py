"""Bounded two-axis servo model; supplied settings are not flight calibration.

Right-handed mount axes: outer shaft +Y, inner trunnion +X, zero boresight +Z.
Mount quaternion and angle signs must be established for the chosen spacecraft.
"""
import copy,math
from reference_frames import vector,quaternion,rotate,inverse

class AntennaGimbal:
 def __init__(self,config):
  keys={'mount_to_body','initial_angles_deg','limits_deg','maximum_rate_deg_s','maximum_acceleration_deg_s2','natural_frequency_hz','damping_ratio','provenance'}
  if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Complete two-axis antenna configuration required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Gimbal provenance required')
  self.mount=quaternion(config['mount_to_body']);self.angles=vector(config['initial_angles_deg'],2,'Initial gimbal angles');self.rate=[0.,0.]
  limits=config['limits_deg']
  if not isinstance(limits,list) or len(limits)!=2:raise ValueError('Two mechanical gimbal limits required')
  self.limits=[vector(x,2,'Gimbal limits') for x in limits]
  for a,(lo,hi) in zip(self.angles,self.limits):
   if not -360<=lo<hi<=360 or not lo<=a<=hi:raise ValueError('Initial gimbal angle outside mechanical limits')
  for key,upper in [('maximum_rate_deg_s',360),('maximum_acceleration_deg_s2',10000),('natural_frequency_hz',20),('damping_ratio',2)]:
   value=vector(config[key],2,key)
   if any(not 0<x<=upper for x in value):raise ValueError('Servo parameter outside numerical envelope')
  self.config=copy.deepcopy(config);self.at_stop=[False,False]
 def direction(self,angles=None):
  s,t=[math.radians(x) for x in (self.angles if angles is None else angles)]
  return rotate(self.mount,[math.sin(s)*math.cos(t),-math.sin(t),math.cos(s)*math.cos(t)])
 def target_angles(self,direction):
  v=vector(direction,3,'Gimbal target');norm=math.hypot(*v)
  if not norm:raise ValueError('Nonzero gimbal target required')
  v=rotate(inverse(self.mount),[x/norm for x in v])
  t=math.degrees(math.asin(max(-1,min(1,-v[1]))))
  s=math.degrees(math.atan2(v[0],v[2])) if math.hypot(v[0],v[2])>1e-12 else self.angles[0]
  candidates=[]
  # Equivalent angle branches preserve physical travel and do not wrap through stops.
  for a,b in ((s,t),(s+180,180-t)):
   for k in range(-2,3):
    for l in range(-2,3):
     angles=[max(lo,min(hi,x)) for x,(lo,hi) in zip((a+360*k,b+360*l),self.limits)]
     d=self.direction(angles);world=rotate(self.mount,v)
     error=sum((x-y)**2 for x,y in zip(d,world));travel=sum((x-y)**2 for x,y in zip(angles,self.angles))
     candidates.append((round(error,12),travel,angles))
  return min(candidates,key=lambda x:x[:2])[2]
 def step(self,dt,target):
  if type(dt) not in (float,int) or not math.isfinite(dt) or not 0<=dt<=60:raise ValueError('Antenna update interval must be between zero and 60 seconds')
  goal=self.target_angles(target);steps=max(1,math.ceil(dt/.001));h=dt/steps
  for _ in range(steps):
   for i in range(2):
    c=self.config;omega=2*math.pi*c['natural_frequency_hz'][i]
    acceleration=omega*omega*(goal[i]-self.angles[i])-2*c['damping_ratio'][i]*omega*self.rate[i]
    limit=c['maximum_acceleration_deg_s2'][i];acceleration=max(-limit,min(limit,acceleration))
    rate=max(-c['maximum_rate_deg_s'][i],min(c['maximum_rate_deg_s'][i],self.rate[i]+h*acceleration))
    position=self.angles[i]+h*rate;lo,hi=self.limits[i]
    if position<lo or position>hi:position=max(lo,min(hi,position));rate=0.
    self.angles[i]=position;self.rate[i]=rate
  self.at_stop=[abs(a-lo)<1e-9 or abs(a-hi)<1e-9 for a,(lo,hi) in zip(self.angles,self.limits)]
  return self.direction()
 def step_unpowered(self,dt):
  # Explicit frictionless coast estimate: no gyro stabilization or drive torque.
  if type(dt) not in (float,int) or not math.isfinite(dt) or not 0<=dt<=.020012:raise ValueError('Unpowered gimbal updates require at most 20 ms')
  for i,(lo,hi) in enumerate(self.limits):
   position=self.angles[i]+dt*self.rate[i]
   if position<lo or position>hi:position=max(lo,min(hi,position));self.rate[i]=0.
   self.angles[i]=position
  self.at_stop=[abs(a-lo)<1e-9 or abs(a-hi)<1e-9 for a,(lo,hi) in zip(self.angles,self.limits)]
  return self.direction()
 def step_rate(self,dt,command_rates,body_rate,time_constants):
  if type(dt) not in (float,int) or not math.isfinite(dt) or not 0<=dt<=(.02+12/1024000+1e-9):raise ValueError('Radar rate updates require at most 20 ms')
  command=vector(command_rates,2,'Radar gyro rate commands')
  omega_body=rotate(inverse(self.mount),vector(body_rate,3,'Radar body rate'))
  tau=vector(time_constants,2,'Radar rate response')
  if any(x<=0 for x in tau):raise ValueError('Positive radar rate response required')
  steps=max(1,math.ceil(dt/.001));h=dt/steps
  angles=self.angles[:];rates=self.rate[:]
  for _ in range(steps):
   shaft,trunnion=[math.radians(x) for x in angles]
   cs,ss,ct,st=math.cos(shaft),math.sin(shaft),math.cos(trunnion),math.sin(trunnion)
   b=[ss*ct,-st,cs*ct];ds=[cs*ct,0.,-ss*ct];dtangent=[-ss*st,-ct,-cs*st]
   wx,wy,wz=omega_body
   motion=[-(wy*b[2]-wz*b[1]),-(wz*b[0]-wx*b[2]),-(wx*b[1]-wy*b[0])]
   # Gyro stabilization cancels body rotation in the tangent plane. Near the
   # shaft singularity no bounded inverse exists, so do not hide the failure.
   if abs(ct)<1e-6:raise ValueError('Radar shaft stabilization singularity')
   compensation=[math.degrees(sum(a*b for a,b in zip(ds,motion))/(ct*ct)),
                 math.degrees(sum(a*b for a,b in zip(dtangent,motion)))]
   for i in range(2):
    c=self.config;limit=c['maximum_rate_deg_s'][i]
    desired=max(-limit,min(limit,command[i]+compensation[i]))
    # Exact first-order rate response stays stable even when tau is shorter
    # than the numerical substep. Apply the physical acceleration bound after it.
    change=(desired-rates[i])*(-math.expm1(-h/tau[i]))
    bound=c['maximum_acceleration_deg_s2'][i]*h;change=max(-bound,min(bound,change))
    rate=max(-limit,min(limit,rates[i]+change))
    position=angles[i]+h*rate;lo,hi=self.limits[i]
    if position<lo or position>hi:position=max(lo,min(hi,position));rate=0.
    angles[i]=position;rates[i]=rate
  self.angles=angles;self.rate=rates
  self.at_stop=[abs(a-lo)<1e-9 or abs(a-hi)<1e-9 for a,(lo,hi) in zip(self.angles,self.limits)]
  return self.direction()
 def snapshot(self):
  return dict(shaft_trunnion_deg=self.angles[:],rate_deg_s=self.rate[:],at_mechanical_stop=self.at_stop[:],configuration=copy.deepcopy(self.config),model='two-axis damped servo with rate/acceleration limits and ideal hard stops',flight_calibration_verified=False)
