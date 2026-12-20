"""Configured CM IMU feedback from rigid vehicle forces and attitude.

Artemis SERVICER207: one PIPA pulse = 5.85 cm/s. Geometry/calibration and
initial stable-member orientation are explicit; no reference trajectory forcing.
"""
import copy,math
from fractions import Fraction
from reference_frames import quaternion,vector,rotate,inverse,multiply,gimbal_angles,AccelerometerCalibration
from rigid_body import cross
from imu_fine_torquer import ImuFineTorquer
from imu_coarse_servo import ImuCoarseServo

class CsmNavigation:
 # Artemis T4RUPT_PROGRAM: normal <=70 deg, warning >70 through85,
 # original coarse-align recovery >85. Keep pulses available to that logic.
 # 89 deg is an explicit numerical guard, not a measured hardware limit.
 middle_limit_rad=math.radians(89.)
 def __init__(self,config):
  keys={'stable_to_inertial','imu_to_body','location_body_m','calibration','fine_torquer','provenance'}
  if not isinstance(config,dict) or set(config)-{'coarse_servo'}!=keys:raise ValueError('Complete CM IMU configuration required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('CM IMU provenance required')
  self.config=copy.deepcopy(config);self.stable=quaternion(config['stable_to_inertial']);self.mount=quaternion(config['imu_to_body']);self.arm=vector(config['location_body_m'],3,'CM IMU arm')
  self.calibration=AccelerometerCalibration(config['calibration']);self.torquer=ImuFineTorquer(config['fine_torquer'])
  self.coarse=ImuCoarseServo(config['coarse_servo'],middle_limit_rad=self.middle_limit_rad) if 'coarse_servo' in config else None
  self.remainders=[Fraction(0)]*3;self.pipa=[0]*3;self.delivered_pipa=[0]*3;self.cdu=[0]*3;self.zero=False;self.channel12=0;self.seconds=0.;self.last_force=[0.,0.,0.]
 def consume(self,address,value):
  if self.coarse:self.coarse.consume(address,value)
  if address==0o12:
   self.channel12=value;self.zero=bool(value&0o20)
   if self.zero:self.cdu=[0]*3
  elif address==0o177:self.stable=self.torquer.apply(self.stable,value)
  elif address in (0o174,0o175,0o176) and value not in (0,0o40000) and self.coarse is None:raise ValueError('CM coarse alignment requires a physical coarse servo')
 def impulse(self,delta_velocity_stable):
  """Physical instantaneous delta-V; no fictitious elapsed time or bias draw."""
  measured=vector(self.calibration.measure_delta_velocity(vector(delta_velocity_stable,3,'Sensor impulse')),3,'Calibrated sensor impulse')
  remainders=[];pulses=[]
  for i,a in enumerate(measured):
   x=self.remainders[i]+Fraction(str(a))/Fraction('0.0585');n=int(x)
   remainders.append(x-n);pulses.append(self.pipa[i]+n)
  self.remainders=remainders;self.pipa=pulses
 def measure(self,dt,position,attitude,rate,alpha,specific,gravity):
  if self.coarse:self.stable=self.coarse.step(dt/2,multiply(attitude,self.mount),self.stable)
  if self.torquer.response is not None:self.stable=self.torquer.step(self.stable,dt/2)
  arm=rotate(attitude,self.arm);point=[a+b for a,b in zip(position,arm)]
  local=rotate(attitude,[a+b for a,b in zip(cross(alpha,self.arm),cross(rate,cross(rate,self.arm)))])
  g0=gravity.acceleration(position);g1=gravity.acceleration(point)
  force=[specific[i]+local[i]+g0[i]-g1[i] for i in range(3)]
  measured=vector(self.calibration.measure(rotate(inverse(self.stable),force)),3,'CM IMU specific force')
  increments=[]
  for i,a in enumerate(measured):
   x=self.remainders[i]+Fraction(str(a*dt))/Fraction('0.0585');n=int(x);self.remainders[i]=x-n;self.pipa[i]+=n;increments.append(n)
  self.seconds+=dt;self.last_force=measured
  if self.coarse:self.stable=self.coarse.step(dt/2,multiply(attitude,self.mount),self.stable)
  if self.torquer.response is not None:self.stable=self.torquer.step(self.stable,dt/2)
  return increments
 def cdu_pulses(self,attitude,elapsed):
  if self.zero:return [0,0,0]
  if type(elapsed) not in (int,float) or not math.isfinite(elapsed) or elapsed<=0:raise ValueError('Positive CDU feedback interval required')
  angles=gimbal_angles(multiply(attitude,self.mount),self.stable,middle_limit_rad=self.middle_limit_rad)
  target=[math.trunc(x/(2*math.pi/32768)) for x in angles];limit=math.floor(6400*elapsed+1e-9);out=[]
  for i,n in enumerate(target):
   delta=(n-self.cdu[i]+16384)%32768-16384;delta=max(-limit,min(limit,delta));self.cdu[i]=(self.cdu[i]+delta)%32768;out.append(delta)
  return out
 def feedback(self,attitude,elapsed):
  pipa=[a-b for a,b in zip(self.pipa,self.delivered_pipa)]
  if max(abs(x) for x in pipa)>10000:raise ValueError('CM pulse boundary exceeds transport envelope')
  cdu=self.cdu_pulses(attitude,elapsed);self.delivered_pipa=self.pipa[:]
  return dict(pipa=pipa,cdu=cdu)
 def snapshot(self):
  return dict(seconds=self.seconds,pipa_pulses=self.pipa[:],pipa_remainders=[str(x) for x in self.remainders],cdu_counts=self.cdu[:],cdu_zero=self.zero,stable_to_inertial=self.stable[:],specific_force_stable_m_s2=self.last_force[:],fine_torquer=self.torquer.snapshot(),configuration=copy.deepcopy(self.config),flight_calibration_verified=False,coarse_alignment_modeled=self.coarse is not None,coarse_servo=self.coarse.snapshot() if self.coarse else None)
