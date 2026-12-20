"""Explicit cooperative uplink eligibility; no ranging-tone/PLL simulation."""
import copy,math
from antenna_signal import AntennaSignal
from antenna_pattern import AntennaPattern
class TransponderLink:
 def __init__(self,config):
  keys={'uplink','target_pattern','reply_eirp_dbm','powered','provenance'}
  if not isinstance(config,dict) or set(config)-keys-{'timing'} or keys-set(config):raise ValueError('Complete cooperative transponder configuration required')
  if type(config['powered']) is not bool or not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Explicit transponder power and provenance required')
  if type(config['reply_eirp_dbm']) not in (int,float) or not math.isfinite(config['reply_eirp_dbm']) or abs(config['reply_eirp_dbm'])>1000:raise ValueError('Finite reply EIRP required')
  # The generic one-way calculator is reused for the outgoing path: its source
  # EIRP is the LM transmitter, its receiver fields describe the CSM transponder.
  self.uplink=AntennaSignal(config['uplink']);self.pattern=AntennaPattern(config['target_pattern'])
  self.config=copy.deepcopy(config)
  self.timing=copy.deepcopy(config.get('timing'))
  if self.timing is not None:
   if not isinstance(self.timing,dict) or set(self.timing)!={'acquisition_seconds','loss_seconds'}:raise ValueError('Complete transponder timing required')
   if any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=600 for v in self.timing.values()):raise ValueError('Finite nonnegative transponder timing required')
  self.last_time=None;self.since=None;self.lost_since=None;self.locked=False
 def evaluate(self,distance,lm_error_deg,target_error_deg,*,seconds=None,visible=True,commit=True):
  if type(visible) is not bool or type(commit) is not bool:raise ValueError('Explicit link visibility and commit flags required')
  if self.timing is not None and (type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.last_time is not None and seconds<self.last_time):raise ValueError('Timed transponder requires finite monotonic time')
  target_loss=self.pattern.loss(target_error_deg)
  incoming=self.uplink.evaluate(distance,lm_error_deg,False)
  incoming['received_power_dbm']-=target_loss;incoming['snr_db']-=target_loss
  u=self.uplink.config
  incoming['good']=distance>=u['minimum_range_m'] and incoming['received_power_dbm']>=u['minimum_signal_dbm'] and incoming['snr_db']>=u['acquire_snr_db']
  eligible=self.config['powered'] and visible and incoming['good']
  locked=self.locked;since=self.since;lost=self.lost_since
  if self.timing is not None:
   if eligible:
    lost=None
    if since is None:since=seconds
    locked=locked or seconds-since+1e-12>=self.timing['acquisition_seconds']
   else:
    since=None
    if lost is None:lost=seconds
    if not self.config['powered'] or seconds-lost+1e-12>=self.timing['loss_seconds']:locked=False
   if commit:self.last_time=seconds;self.since=since;self.lost_since=lost;self.locked=locked
  else:locked=eligible
  return dict(reply_available=eligible and locked,carrier_locked=locked,eligible_since_seconds=since,lost_since_seconds=lost,uplink=incoming,target_pointing_loss_db=target_loss,reply_eirp_dbm=self.config['reply_eirp_dbm']-target_loss,flight_calibration_verified=False,model='sampled cooperative acquisition gate; no beacon, PLL circuit or ranging tones' if self.timing else 'cooperative uplink sensitivity gate; ideal instantaneous reply, no beacon or PLL')
