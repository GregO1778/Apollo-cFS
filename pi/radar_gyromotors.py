"""Four estimated gyromotors, two per antenna axis, with manual selection.

TN D-6849 establishes four units and manual selection on LM-5 onward. Axes,
transfer parameters and error values here are declared engineering estimates.
No automatic fallback conceals a failed selected motor.
"""
import copy,math
from reference_frames import vector
class GyromotorAssembly:
 def __init__(self,config):
  if not isinstance(config,dict) or set(config)!={'units','selection','provenance'}:raise ValueError('Complete gyromotor configuration required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Gyromotor provenance required')
  units=config['units']
  if not isinstance(units,list) or len(units)!=4:raise ValueError('Four gyromotors required: shaft A/B, trunnion A/B')
  for c in units:
   if not isinstance(c,dict) or set(c)!={'bias_rad_s','scale_ppm','time_constant_s','warmup_seconds'}:raise ValueError('Complete gyromotor response required')
   if any(type(v) not in (int,float) or not math.isfinite(v) for v in c.values()) or abs(c['bias_rad_s'])>1 or abs(c['scale_ppm'])>100000 or not 1e-6<=c['time_constant_s']<=60 or not 0<=c['warmup_seconds']<=600:raise ValueError('Gyromotor response outside envelope')
  self._selection(config['selection']);self.config=copy.deepcopy(config);self.selection=config['selection'][:];self.failed=[False]*4;self.powered=True;self.since=[0.]*4;self.values=[0.]*4;self.last=None;self.ready=False
 @staticmethod
 def _selection(value):
  if not isinstance(value,list) or len(value)!=2 or any(type(x)is not int or x not in (0,1) for x in value):raise ValueError('Manual shaft/trunnion selections must be 0 or 1')
 def _time(self,t):
  if type(t) not in (int,float) or not math.isfinite(t) or t<0 or self.last is not None and t<self.last:raise ValueError('Monotonic gyromotor timestamp required')
 def set_hardware(self,t,*,powered=None,failed=None,selection=None):
  self._time(t)
  if powered is not None and type(powered)is not bool:raise ValueError('Explicit gyro supply required')
  if failed is not None and (not isinstance(failed,list) or len(failed)!=4 or any(type(x)is not bool for x in failed)):raise ValueError('Four explicit failure flags required')
  if selection is not None:self._selection(selection)
  if powered is not None and powered!=self.powered:self.powered=powered;self.since=[t]*4;self.values=[0.]*4
  if failed is not None:
   for i,(old,new) in enumerate(zip(self.failed,failed)):
    if old!=new:self.values[i]=0.;self.since[i]=t
   self.failed=failed[:]
  if selection is not None:self.selection=selection[:]
  self.last=t;self.ready=False
 def measure(self,t,axis_rates):
  self._time(t);rate=vector(axis_rates,2,'Gyromotor axis rates');dt=0. if self.last is None else t-self.last
  if dt>.020012:raise ValueError('Gyromotors require at most 20 ms updates')
  values=[];available=[]
  for i,c in enumerate(self.config['units']):
   active=self.powered and not self.failed[i];wanted=rate[i//2]*(1+c['scale_ppm']*1e-6)+c['bias_rad_s']
   values.append(self.values[i]+(wanted-self.values[i])*(-math.expm1(-dt/c['time_constant_s'])) if active else 0.)
   available.append(active and t-self.since[i]+1e-12>=c['warmup_seconds'])
  indices=[self.selection[0],2+self.selection[1]];ready=all(available[i] for i in indices)
  self.last=t;self.values=values;self.ready=ready
  return dict(ready=ready,axis_rates_rad_s=[values[i] for i in indices],selected_units=indices,available=available)
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),selection=self.selection[:],failed=self.failed[:],powered=self.powered,spinup_since_seconds=self.since[:],measured_rates_rad_s=self.values[:],last_seconds=self.last,ready=self.ready,automatic_selection=False,flight_calibration_verified=False)
