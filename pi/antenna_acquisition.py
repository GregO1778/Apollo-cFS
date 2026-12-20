"""Configurable acquisition/tracking bench; no flight calibration inferred."""
from antenna_signal import AntennaSignal
from antenna_gimbal import AntennaGimbal
from radar_antenna_control import RadarAntennaControl
from transponder_link import TransponderLink
import copy
import math
from reference_frames import vector
from rigid_body import cross

def angle(a,b):return math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(a,b)))))
def unit(v):
 n=math.hypot(*v)
 if not n or not math.isfinite(n):raise ValueError('Finite nonzero antenna direction required')
 return [x/n for x in v]
def slew(a,b,limit):
 error=angle(a,b)
 if error<=limit or error<1e-12:return b[:]
 tangent=[b[i]-math.cos(error)*a[i] for i in range(3)]
 if math.hypot(*tangent)<1e-12:
  axis=min(range(3),key=lambda i:abs(a[i]));basis=[float(i==axis) for i in range(3)];tangent=cross(a,basis)
 tangent=unit(tangent)
 return unit([math.cos(limit)*a[i]+math.sin(limit)*tangent[i] for i in range(3)])

class AntennaAcquisition:
 def __init__(self,config):
  keys={'boresight_body','capture_half_angle_deg','acquisition_seconds','maximum_range_m','calibration_source'}
  if not isinstance(config,dict) or set(config)-keys-{'dynamics','signal','gimbal','transponder','lgc_control','tracking_electronics'} or keys-set(config):raise ValueError('Complete acquisition configuration required')
  self.boresight=unit(vector(config['boresight_body'],3,'Antenna boresight'));self.home=self.boresight[:]
  for key in ('capture_half_angle_deg','acquisition_seconds','maximum_range_m'):
   if type(config[key]) not in (int,float) or not math.isfinite(config[key]):raise ValueError('Finite acquisition parameters required')
  if not 0<config['capture_half_angle_deg']<=180 or not 0<=config['acquisition_seconds']<=600 or config['maximum_range_m']<=0:raise ValueError('Invalid acquisition envelope')
  if not isinstance(config['calibration_source'],str) or not config['calibration_source'].strip():raise ValueError('Parameter provenance required')
  self.dynamics=copy.deepcopy(config.get('dynamics'))
  if self.dynamics is not None:
   d=self.dynamics
   if not isinstance(d,dict) or set(d)!={'slew_rate_deg_s','tracking_half_angle_deg','loss_seconds','search_rate_deg_s','search_half_angle_deg'}:raise ValueError('Complete antenna dynamics required')
   if any(type(v) not in (int,float) or not math.isfinite(v) for v in d.values()):raise ValueError('Finite antenna dynamics required')
   if not 0<d['slew_rate_deg_s']<=360 or not config['capture_half_angle_deg']<=d['tracking_half_angle_deg']<=180 or not 0<=d['loss_seconds']<=60 or not 0<=d['search_rate_deg_s']<=360 or not 0<=d['search_half_angle_deg']<=180:raise ValueError('Antenna dynamics outside bench limits')
  self.signal=AntennaSignal(config['signal']) if 'signal' in config else None
  self.gimbal=AntennaGimbal(config['gimbal']) if 'gimbal' in config else None
  if self.gimbal:
   if self.dynamics is None:raise ValueError('Gimbal requires an acquisition/search controller')
   if math.hypot(*[a-b for a,b in zip(self.boresight,self.gimbal.direction())])>1e-8:raise ValueError('Initial boresight must match gimbal angles and mounting')
  self.control=RadarAntennaControl(config['lgc_control']) if 'lgc_control' in config else None
  if self.control and not self.gimbal:raise ValueError('LGC radar control requires mechanical gimbal geometry')
  from radar_tracking_electronics import TrackingElectronics
  self.electronics=TrackingElectronics(config['tracking_electronics']) if 'tracking_electronics' in config else None
  if self.electronics and (not self.control or not self.signal):raise ValueError('Tracking electronics require LGC control, gimbal and receiver')
  self.transponder=TransponderLink(config['transponder']) if 'transponder' in config else None
  if self.transponder and not self.signal:raise ValueError('Cooperative transponder requires downlink receiver configuration')
  self.transponder_state=None
  self.signal_state=None
  self.config=copy.deepcopy(config);self.since=None;self.last_time=None;self.locked=False;self.error_deg=None;self.lost_since=None;self.valid=False
 def update(self,seconds,line_of_sight_body,distance,visible,target_error_deg=None,body_rate=None):
  if self.electronics:
   candidate=copy.deepcopy(self)
   result=candidate._update(seconds,line_of_sight_body,distance,visible,target_error_deg,body_rate)
   self.__dict__.update(candidate.__dict__);return result
  return self._update(seconds,line_of_sight_body,distance,visible,target_error_deg,body_rate)
 def _update(self,seconds,line_of_sight_body,distance,visible,target_error_deg=None,body_rate=None):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.last_time is not None and seconds<self.last_time:raise ValueError('Acquisition time must be finite and monotonic')
  los=unit(vector(line_of_sight_body,3,'Target line of sight'))
  if type(distance) not in (int,float) or not math.isfinite(distance) or distance<=0 or type(visible) is not bool:raise ValueError('Invalid target geometry')
  if self.transponder and (type(target_error_deg) not in (int,float) or not math.isfinite(target_error_deg) or not 0<=target_error_deg<=180):raise ValueError('Cooperative link requires target antenna pointing')
  dt=0 if self.last_time is None else seconds-self.last_time;d=self.dynamics
  if self.control:
   self.control.rates()
   body_rate=vector(body_rate,3,'Radar body angular rate')
   if dt>(.02+12/1024000+1e-9):raise ValueError('LGC radar updates require at most 20 ms')
  if self.gimbal and dt>60:raise ValueError('Gimbal updates must be at most 60 seconds apart')
  def received(error,commit=True):
   if not self.signal:return None
   reply=None
   if self.transponder:
    self.transponder_state=self.transponder.evaluate(distance,error,target_error_deg,seconds=seconds,visible=visible,commit=commit)
    reply=self.transponder_state['reply_eirp_dbm']
   result=self.signal.evaluate(distance,error,self.locked,source_eirp_dbm=reply)
   if self.transponder:result['good']=result['good'] and self.transponder_state['reply_available']
   return result
  tolerance=d['tracking_half_angle_deg'] if d and self.locked else self.config['capture_half_angle_deg']
  eligible=visible and distance<=self.config['maximum_range_m']
  tracking_eligible=eligible and (not self.signal or received(math.degrees(angle(self.boresight,los)),commit=False)['good'])
  automatic=self.control is None or self.control.auto_track
  if self.electronics:
   measurement=self.electronics.measure(seconds,self.gimbal,los,body_rate,tracking_eligible)
   eligible=eligible and measurement['ready'];tracking_eligible=tracking_eligible and measurement['ready']
   if not measurement['ready']:
    # A failed/unready physical tracking chain cannot retain a prior RF lock.
    self.locked=False;self.since=None
  if self.electronics and dt:
   if not self.electronics.powered:self.boresight=self.gimbal.step_unpowered(dt)
   else:
    rates=self.control.rates() if measurement['ready'] else [0.,0.]
    if automatic and tracking_eligible and math.degrees(angle(self.boresight,los))<=tolerance:
     rates=measurement['tracking_rates_deg_s'][:]
     ct=math.cos(math.radians(self.gimbal.angles[1]))
     if abs(ct)<1e-6:raise ValueError('Radar shaft tracking singularity')
     rates[0]/=ct
    self.boresight=self.gimbal.step_rate(dt,rates,measurement['measured_body_rate_rad_s'] if measurement['ready'] else [0.,0.,0.],self.control.config['rate_time_constant_s'])
  elif self.control and dt and not (automatic and tracking_eligible and math.degrees(angle(self.boresight,los))<=tolerance):
   self.boresight=self.gimbal.step_rate(dt,self.control.rates(),body_rate,self.control.config['rate_time_constant_s'])
  elif d and dt:
   # Target-directed tracking only while it is inside the current acceptance cone.
   # Otherwise scan deterministically about the parked axis; no hidden LOS chasing.
   if tracking_eligible and math.degrees(angle(self.boresight,los))<=tolerance:target=los
   else:
    axis=min(range(3),key=lambda i:abs(self.home[i]));u=unit(cross(self.home,[float(i==axis) for i in range(3)]));v=cross(self.home,u)
    phase=math.radians(d['search_rate_deg_s']*seconds);cone=math.radians(d['search_half_angle_deg'])
    target=[math.cos(cone)*self.home[i]+math.sin(cone)*(math.cos(phase)*u[i]+math.sin(phase)*v[i]) for i in range(3)]
   self.boresight=self.gimbal.step(dt,target) if self.gimbal else slew(self.boresight,target,math.radians(d['slew_rate_deg_s']*dt))
  self.error_deg=math.degrees(angle(self.boresight,los));self.last_time=seconds
  if self.signal:
   self.signal_state=received(self.error_deg)
   eligible=eligible and self.signal_state['good']
  self.valid=automatic and eligible and self.error_deg<=tolerance
  if self.valid:
   self.lost_since=None
   if self.since is None:self.since=seconds
   self.locked=self.locked or seconds-self.since+1e-12>=self.config['acquisition_seconds']
  else:
   self.since=None
   if self.lost_since is None:self.lost_since=seconds
   if not d or seconds-self.lost_since+1e-12>=d['loss_seconds']:self.locked=False
  # Loss hysteresis preserves tracking state, never falsely declares good data.
  return self.locked and self.valid
 def snapshot(self):
  result=dict(locked=self.locked,data_good=self.locked and self.valid,pointing_error_deg=self.error_deg,eligible_since_seconds=self.since,lost_since_seconds=self.lost_since,boresight_body=self.boresight[:],configuration=copy.deepcopy(self.config),flight_calibration_verified=False,servo_dynamics_modeled=bool(self.dynamics),servo_model='rate-limited direction with conical search; not gimbal or monopulse electronics' if self.dynamics else 'fixed boresight')

  if self.gimbal:
   result['gimbal']=self.gimbal.snapshot();result['servo_model']='two-axis damped servo with mechanical stops'
  if self.control:
   result['lgc_control']=self.control.snapshot()
   result['servo_model']='LGC rate-command response with body-rate stabilization; position servo during automatic tracking'
  if self.electronics:
   result['tracking_electronics']=self.electronics.snapshot();result['servo_model']='estimated monopulse difference/sum rate drive with finite gyro measurement and mechanical limits'
  if self.transponder:result['transponder']=copy.deepcopy(self.transponder_state)
  if self.signal:result['signal']=copy.deepcopy(self.signal_state)
  return result
