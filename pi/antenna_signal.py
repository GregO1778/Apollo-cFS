"""One-way cooperative-transponder receive link; explicit, uncalibrated pattern."""
import math
from antenna_pattern import AntennaPattern

class AntennaSignal:
 def __init__(self,config):
  keys={'frequency_hz','transponder_eirp_dbm','receiver_gain_dbi','noise_figure_db','noise_temperature_k','bandwidth_hz','minimum_signal_dbm','acquire_snr_db','track_snr_db','beamwidth_deg','loss_db','minimum_range_m','provenance'}
  if not isinstance(config,dict) or set(config)-keys-{'pattern'} or keys-set(config):raise ValueError('Complete antenna signal configuration required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Signal parameter provenance required')
  if any(type(v) not in (int,float) or not math.isfinite(v) for k,v in config.items() if k not in ('provenance','pattern')):raise ValueError('Finite signal parameters required')
  if not 1<=config['frequency_hz']<=1e12 or not 1<=config['noise_temperature_k']<=1e6 or not 1e-12<=config['bandwidth_hz']<=1e12:raise ValueError('Invalid receiver frequency, temperature or bandwidth')
  if not 1e-6<=config['beamwidth_deg']<=180 or config['loss_db']<0 or not 0<=config['noise_figure_db']<=100 or config['minimum_range_m']<=0 or config['track_snr_db']>config['acquire_snr_db']:raise ValueError('Invalid signal limits')
  if any(abs(config[k])>1000 for k in ('transponder_eirp_dbm','receiver_gain_dbi','minimum_signal_dbm','acquire_snr_db','track_snr_db')):raise ValueError('Signal levels outside numerical range')
  self.pattern=AntennaPattern(config['pattern']) if 'pattern' in config else None
  import copy
  self.config=copy.deepcopy(config)
 def evaluate(self,distance,error_deg,tracking,source_eirp_dbm=None):
  if type(distance) not in (int,float) or not math.isfinite(distance) or distance<=0 or type(error_deg) not in (int,float) or not math.isfinite(error_deg) or not 0<=error_deg<=180 or type(tracking) is not bool:raise ValueError('Invalid antenna signal geometry')
  c=self.config
  eirp=c['transponder_eirp_dbm'] if source_eirp_dbm is None else source_eirp_dbm
  if type(eirp) not in (int,float) or not math.isfinite(eirp) or abs(eirp)>1300:raise ValueError('Invalid source EIRP')
  # Free-space one-way link, not passive R^-4 radar: the CSM retransmits.
  free_space=20*math.log10(distance)+20*math.log10(4*math.pi*c['frequency_hz']/299792458.)
  ratio=error_deg/c['beamwidth_deg'];pointing=self.pattern.loss(error_deg) if self.pattern else (300. if ratio>=5 else 12*ratio**2)
  received=eirp+c['receiver_gain_dbi']-free_space-pointing-c['loss_db']
  # Noise factor references 290 K; supplied temperature is antenna input noise.
  noise=10*math.log10(1.380649e-23*c['bandwidth_hz']*(c['noise_temperature_k']+290*math.expm1(c['noise_figure_db']*math.log(10)/10)))+30
  snr=received-noise;threshold=c['track_snr_db'] if tracking else c['acquire_snr_db']
  return dict(received_power_dbm=received,noise_power_dbm=noise,snr_db=snr,required_snr_db=threshold,pointing_loss_db=pointing,free_space_loss_db=free_space,
              good=distance>=c['minimum_range_m'] and received>=c['minimum_signal_dbm'] and snr>=threshold,
              model=('one-way transponder link; supplied axisymmetric pattern and thermal noise' if self.pattern else 'one-way transponder link; Gaussian main lobe, thermal noise; no measured sidelobes'),flight_calibration_verified=False)
