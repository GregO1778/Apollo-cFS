"""Estimated sampled carrier and three-tone range tracker, not a PLL circuit.

TN D-6849 supplies the 200/6400/204800 Hz tone architecture. Response,
lock tolerances and noise are explicitly configured engineering estimates.
The receiver consumes measured phases/frequency, never geometric range.
"""
import copy,math
C=299792458.
TONES=(200.,6400.,204800.)

def echo_observables(distance,rate,frequency_per_rate,phase_errors=(0.,0.,0.),frequency_error=0.):
 if any(type(x) not in (int,float) or not math.isfinite(x) for x in (distance,rate,frequency_per_rate,frequency_error)) or distance<=0 or frequency_per_rate<=0:raise ValueError('Finite positive range and frequency scale required')
 if len(phase_errors)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in phase_errors):raise ValueError('Three finite phase errors required')
 phases=[((2*f*(distance/C))+e)%1. for f,e in zip(TONES,phase_errors)];frequency=-rate*frequency_per_rate+frequency_error
 if not all(math.isfinite(x) for x in phases+[frequency]):raise ValueError('Echo observables outside finite numerical envelope')
 return phases,frequency

class RendezvousReceiver:
 def __init__(self,config):
  keys={'frequency_per_rate_hz_per_m_s','carrier_time_constant_s','carrier_slew_hz_s','capture_hz','lock_error_hz','acquisition_seconds','phase_consistency_cycles','minimum_range_m','maximum_range_m','provenance'}
  if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Complete rendezvous receiver configuration required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Receiver provenance required')
  for k in keys-{'provenance'}:
   x=config[k]
   if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite receiver parameter: '+k)
  bounds={'frequency_per_rate_hz_per_m_s':(1e-6,1e6),'carrier_time_constant_s':(1e-6,60.),'carrier_slew_hz_s':(1e-6,1e12),'capture_hz':(1e-6,1e9),'lock_error_hz':(1e-12,1e8),'acquisition_seconds':(1e-6,600.)}
  if any(not lo<=config[k]<=hi for k,(lo,hi) in bounds.items()):raise ValueError('Receiver transfer parameter outside numerical envelope')
  if config['maximum_range_m']>=C/(2*TONES[0]) or config['minimum_range_m']>=config['maximum_range_m']:raise ValueError('Range must fit the coarsest tone ambiguity interval')
  if config['phase_consistency_cycles']>=.25 or config['lock_error_hz']>=config['capture_hz']:raise ValueError('Invalid receiver lock envelope')
  self.config=copy.deepcopy(config);self.last=None;self.frequency=0.;self.since=None;self.powered=True;self.slips=0;self.state=None
 def measure(self,seconds,phases,frequency,*,signal_good,powered=True,tone_valid=(True,True,True),cycle_slip=False):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.last is not None and seconds<self.last:raise ValueError('Monotonic receiver time required')
  dt=0. if self.last is None else seconds-self.last
  if dt>.020012:raise ValueError('Receiver updates require at most 20 ms')
  if any(type(x)is not bool for x in (signal_good,powered,cycle_slip)) or len(tone_valid)!=3 or any(type(x)is not bool for x in tone_valid):raise ValueError('Explicit receiver eligibility flags required')
  if len(phases)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) or not 0<=x<1 for x in phases):raise ValueError('Three wrapped measured tone phases required')
  if type(frequency) not in (int,float) or not math.isfinite(frequency):raise ValueError('Finite measured frequency required')
  c=self.config;estimate=self.frequency if powered and self.powered else 0.
  eligible=powered and signal_good and all(tone_valid) and not cycle_slip and abs(frequency)<=c['capture_hz']
  range_m=None;consistency=[]
  if eligible:
   # Successively refine the coarsest-tone range; only received phases are used.
   range_m=phases[0]*C/(2*TONES[0])
   for f,p in zip(TONES[1:],phases[1:]):
    period=C/(2*f);cycles=math.floor(range_m/period-p+.5);range_m=(cycles+p)*period
   # Coarse phase is circular: refinement can cross either end of its
   # ambiguity interval. Fold the reconstructed result into that same interval.
   range_m%=C/(2*TONES[0])
   consistency=[abs((2*f*range_m/C-p+.5)%1.-.5) for f,p in zip(TONES,phases)]
   eligible=c['minimum_range_m']<=range_m<=c['maximum_range_m'] and max(consistency)<=c['phase_consistency_cycles']
   wanted=(frequency-estimate)*(-math.expm1(-dt/c['carrier_time_constant_s']))
   bound=c['carrier_slew_hz_s']*dt;estimate+=max(-bound,min(bound,wanted))
  error=frequency-estimate;in_lock=eligible and abs(error)<=c['lock_error_hz']
  since=self.since if in_lock and self.powered==powered else None
  if in_lock and since is None:since=seconds
  good=in_lock and seconds-since+1e-12>=c['acquisition_seconds']
  if not powered:estimate=0.
  state=dict(good=good,range_m=range_m if good else None,range_rate_m_s=-estimate/c['frequency_per_rate_hz_per_m_s'] if good else None,carrier_estimate_hz=estimate,carrier_error_hz=error,phase_consistency_cycles=consistency,eligible_since_seconds=since,received_phases_cycles=list(phases),received_frequency_hz=frequency,tone_valid=list(tone_valid),powered=powered,signal_good=signal_good,cycle_slip=cycle_slip,flight_calibration_verified=False)
  self.last=seconds;self.frequency=estimate;self.since=since;self.powered=powered;self.slips+=int(cycle_slip);self.state=state
  return copy.deepcopy(state)
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),last_seconds=self.last,detected_cycle_slips=self.slips,state=copy.deepcopy(self.state),model='estimated sampled frequency tracker and three-tone ambiguity resolution; no PLL circuit or measured flight transfer function')
