"""Estimated amplitude-monopulse and finite gyro measurement response.

NASA TN D-6849 establishes the architecture, not these transfer parameters.
The explicit configuration is a reproducible engineering estimate. No measured
LM-12 electronics, circuit simulation, or historical calibration is claimed.
"""
import copy,math
from reference_frames import vector,inverse,rotate
from radar_gyromotors import GyromotorAssembly
from rigid_body import cross

class TrackingElectronics:
 def __init__(self,config):
  keys={'beamwidth_deg','feed_squint_deg','ratio_time_constant_s','rate_gain_deg_s','gyro_time_constant_s','gyro_bias_rad_s','gyro_scale_ppm','warmup_seconds','provenance'}
  if not isinstance(config,dict) or set(config)-keys-{'gyromotors'} or keys-set(config):raise ValueError('Complete tracking electronics configuration required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Tracking electronics provenance required')
  for k,lo,hi in [('beamwidth_deg',.001,180),('feed_squint_deg',.001,45),('ratio_time_constant_s',.000001,60),('gyro_time_constant_s',.000001,60),('warmup_seconds',0,600)]:
   x=config[k]
   if type(x) not in (int,float) or not math.isfinite(x) or not lo<=x<=hi:raise ValueError('Tracking electronics parameter outside declared envelope: '+k)
  gains=vector(config['rate_gain_deg_s'],2,'Monopulse gains')
  if any(not 0<x<=360 for x in gains):raise ValueError('Positive bounded monopulse gains required')
  bias=vector(config['gyro_bias_rad_s'],3,'Gyro bias');scale=vector(config['gyro_scale_ppm'],3,'Gyro scale')
  if any(abs(x)>1 for x in bias) or any(abs(x)>100000 for x in scale):raise ValueError('Gyro error outside declared envelope')
  self.gyromotors=GyromotorAssembly(config['gyromotors']) if 'gyromotors' in config else None
  if self.gyromotors and (any(bias) or any(scale)):raise ValueError('Redundant unit errors must be specified per gyromotor, not duplicated as body gyro errors')
  self.config=copy.deepcopy(config);self.powered=True;self.failed_axes=[False,False,False];self.power_since=0.;self.last=None;self.ratios=[0.,0.];self.gyro=[0.,0.,0.];self.ready=False;self.raw_ratios=[0.,0.]
 def set_hardware(self,seconds,*,powered=None,failed_axes=None,failed_gyromotors=None,gyro_selection=None):
  self._time(seconds)
  if powered is not None and type(powered) is not bool:raise ValueError('Explicit electronics power required')
  if failed_axes is not None and (not isinstance(failed_axes,list) or len(failed_axes)!=3 or any(type(x)is not bool for x in failed_axes)):raise ValueError('Three explicit gyro failure flags required')
  if (failed_gyromotors is not None or gyro_selection is not None) and not self.gyromotors:raise ValueError('Explicit redundant gyromotors required')
  if self.gyromotors:self.gyromotors.set_hardware(seconds,powered=powered,failed=failed_gyromotors,selection=gyro_selection)
  if powered is not None and powered!=self.powered:
   self.powered=powered;self.power_since=seconds;self.ratios=[0.,0.];self.gyro=[0.,0.,0.];self.ready=False
  if failed_axes is not None:
   if any(old and not new for old,new in zip(self.failed_axes,failed_axes)):
    self.power_since=seconds;self.gyro=[0.,0.,0.]
   if failed_axes!=self.failed_axes:self.ready=False
   self.failed_axes=failed_axes[:]
  self.last=seconds
 def _time(self,seconds):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.last is not None and seconds<self.last:raise ValueError('Monotonic electronics timestamp required')
 def measure(self,seconds,gimbal,los,body_rate,signal_good):
  self._time(seconds)
  v=vector(los,3,'Monopulse direction');length=math.hypot(*v)
  if not length or type(signal_good)is not bool:raise ValueError('Nonzero direction and explicit receiver eligibility required')
  rate=vector(body_rate,3,'Gyro input rate');dt=0. if self.last is None else seconds-self.last
  if dt>.020012:raise ValueError('Tracking electronics require at most 20 ms updates')
  c=self.config;local=rotate(inverse(gimbal.mount),[x/length for x in v]);s,t=map(math.radians,gimbal.angles)
  forward=[math.sin(s)*math.cos(t),-math.sin(t),math.cos(s)*math.cos(t)]
  tangents=[[math.cos(s),0.,-math.sin(s)],[-math.sin(s)*math.sin(t),-math.cos(t),-math.cos(s)*math.sin(t)]]
  axial=sum(a*b for a,b in zip(local,forward));raw=[0.,0.]
  if self.powered and signal_good and axial>0:
   errors=[math.degrees(math.atan2(sum(a*b for a,b in zip(local,u)),axial)) for u in tangents]
   # Gaussian voltage feeds. Difference/sum of the two opposing feed pairs
   # reduces analytically to tanh(k*angle); no truth-angle servo shortcut.
   k=4*math.log(2)*c['feed_squint_deg']/c['beamwidth_deg']**2
   raw=[math.tanh(k*a) for a in errors]
  a=-math.expm1(-dt/c['ratio_time_constant_s']);b=-math.expm1(-dt/c['gyro_time_constant_s'])
  ratio=[old+a*(wanted-old) for old,wanted in zip(self.ratios,raw)] if self.powered else [0.,0.]
  local_rate=rotate(inverse(gimbal.mount),rate)
  measured_local=[x*(1+ppm*1e-6)+bias for x,ppm,bias in zip(local_rate,c['gyro_scale_ppm'],c['gyro_bias_rad_s'])]
  gyro=[old+b*(wanted-old) if self.powered and not failed else 0. for old,wanted,failed in zip(self.gyro,measured_local,self.failed_axes)]
  ready=self.powered and not any(self.failed_axes) and seconds-self.power_since+1e-12>=c['warmup_seconds']
  if self.gyromotors:
   # Two orthogonal sensitivity axes span only the observable LOS tangent
   # rotation. Spin about boresight cannot change pointing and is not inferred.
   axes=[cross(forward,u) for u in tangents]
   observed=self.gyromotors.measure(seconds,[sum(x*y for x,y in zip(local_rate,a)) for a in axes])
   gyro=[sum(observed['axis_rates_rad_s'][j]*axes[j][i] for j in range(2)) for i in range(3)]
   ready=ready and observed['ready']
  self.last=seconds;self.ratios=ratio;self.gyro=gyro;self.raw_ratios=raw;self.ready=ready
  return dict(ready=ready,tracking_rates_deg_s=[x*g if ready and signal_good else 0. for x,g in zip(ratio,c['rate_gain_deg_s'])],measured_body_rate_rad_s=rotate(gimbal.mount,gyro))
 def snapshot(self):
  return dict(**({'gyromotors':self.gyromotors.snapshot()} if self.gyromotors else {}),configuration=copy.deepcopy(self.config),powered=self.powered,failed_gyro_axes=self.failed_axes[:],ready=self.ready,power_since_seconds=self.power_since,last_seconds=self.last,raw_difference_sum=self.raw_ratios[:],filtered_difference_sum=self.ratios[:],measured_mount_rate_rad_s=self.gyro[:],flight_calibration_verified=False,model='estimated Gaussian amplitude monopulse and first-order gyro measurement; no circuit-level or measured calibration')
