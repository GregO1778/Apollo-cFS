"""Engineering-estimate Saturn telemetry transport to a rotating ground station.

Uses the existing one-way free-space/thermal-noise model. The deterministic
JSON/CRC frame is a test transport, NOT a recovered Saturn PCM format. Finite
transmit energy, serialization, propagation delay, horizon blockage and link
loss are represented; modulation and detached-stage transmitters are not.
"""
import copy,math,json,binascii,hashlib
from antenna_signal import AntennaSignal
from reference_frames import vector
ANTENNA_COMMANDS={0o72:'high',0o52:'low',0o7:'omni'}
class SaturnDownlink:
 def __init__(self,c):
  required={'signal','ground_position_m','ground_rotation_rad_s','surface_radius_m','period_s','bit_rate','battery_j','transmitter_w','powered','provenance'}
  if not isinstance(c,dict) or set(c)-{'antenna_switch','ccs_subcarrier'}!=required:raise ValueError('Complete telemetry link definition required')
  for k in ('surface_radius_m','period_s','bit_rate','battery_j','transmitter_w'):
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive finite transport parameters required')
  if c['period_s']<.02 or c['bit_rate']>1e9:raise ValueError('Bounded sampled telemetry timing required')
  if type(c['powered']) is not bool or type(c['ground_rotation_rad_s']) not in (int,float) or not math.isfinite(c['ground_rotation_rad_s']):raise ValueError('Explicit supply and finite +Z ground rotation required')
  self.ground=vector(c['ground_position_m'],3,'Ground station');self.signal=AntennaSignal(c['signal'])
  if math.hypot(*self.ground)<=c['surface_radius_m']:raise ValueError('Ground antenna must be above reference sphere')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Telemetry estimate provenance required')
  self.subcarrier_inhibited=False;self.subcarrier_events=[]
  if 'ccs_subcarrier' in c:
   sub=c['ccs_subcarrier']
   if not isinstance(sub,dict) or set(sub)!={'failed_inhibit','stuck_inhibited','provenance'} or any(type(sub[k]) is not bool for k in ('failed_inhibit','stuck_inhibited')) or not isinstance(sub['provenance'],str) or not sub['provenance'].strip():raise ValueError('Explicit CCS-only subcarrier contact required')
  self.antenna=None;self.antenna_events=[]
  if 'antenna_switch' in c:
   a=c['antenna_switch']
   if not isinstance(a,dict) or set(a)!={'initial','eirp_dbm','failed_paths','provenance'} or a['initial'] not in ('high','low','omni'):raise ValueError('Explicit antenna switch definition required')
   if not isinstance(a['eirp_dbm'],dict) or set(a['eirp_dbm'])!={'high','low','omni'} or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>1000 for v in a['eirp_dbm'].values()):raise ValueError('Three finite antenna EIRP estimates required')
   if not isinstance(a['failed_paths'],list) or any(x not in ('high','low','omni') for x in a['failed_paths']) or len(set(a['failed_paths']))!=len(a['failed_paths']):raise ValueError('Unique known failed RF paths required')
   if not isinstance(a['provenance'],str) or not a['provenance'].strip():raise ValueError('Antenna switch provenance required')
   self.antenna=a['initial']
  self.config=copy.deepcopy(c);self.seconds=0.;self.battery_j=c['battery_j'];self.used_j=0.;self.next_send=0.;self.pending=None;self.sent=0;self.received=0;self.lost=0;self.last_received=None;self.last_link=None;self.receive_digest=bytes(32)
 def command(self,address,seconds):
  if type(address) is int and address==0o112 and 'ccs_subcarrier' in self.config:
   if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact CCS selector epoch required')
   if self.config['powered'] and self.battery_j>0 and not self.config['ccs_subcarrier']['failed_inhibit']:self.subcarrier_inhibited=True
   if self.pending is not None and self.subcarrier_inhibited:self.pending['good']=False
   self.subcarrier_events.append(dict(seconds=seconds,address=address,inhibited=self.subcarrier_inhibited));return True
  if self.antenna is None or type(address) is not int or address not in ANTENNA_COMMANDS:return False
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact RF selector epoch required')
  # Estimated latched RF switch; absent supply loses the command. No recovery
  # replay, mechanical slew or recovered antenna pointing pattern is implied.
  if self.config['powered'] and self.battery_j>0:self.antenna=ANTENNA_COMMANDS[address]
  self.antenna_events.append(dict(seconds=seconds,address=address,selected=self.antenna));return True
 def geometry(self,position,seconds):
  angle=seconds*self.config['ground_rotation_rad_s'];co=math.cos(angle);si=math.sin(angle);g=[self.ground[0]*co-self.ground[1]*si,self.ground[0]*si+self.ground[1]*co,self.ground[2]]
  d=[a-b for a,b in zip(position,g)];d2=sum(x*x for x in d);distance=math.sqrt(d2)
  if distance==0:raise ValueError('Coincident telemetry transmitter and receiver')
  t=min(1.,max(0.,-sum(a*b for a,b in zip(g,d))/d2));nearest=math.hypot(*[a+t*b for a,b in zip(g,d)])
  return distance,nearest>self.config['surface_radius_m']
 @staticmethod
 def frame(sequence,seconds,words):
  raw=json.dumps(dict(sequence=sequence,seconds=seconds,words=words),sort_keys=True,separators=(',',':'),allow_nan=False).encode('ascii')
  return raw,binascii.crc_hqx(raw,0xffff)
 def advance(self,seconds,position,words):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone telemetry boundary required')
  position=vector(position,3,'Transmitter position')
  if not isinstance(words,dict) or set(words)!={'SIC','SII','SIVB','IU'} or any(not isinstance(row,dict) or any(not isinstance(k,str) or not k or v is not None and (type(v) is not int or not 0<=v<2**24) for k,v in row.items()) for row in words.values()):raise ValueError('Four quantized instrument groups required')
  distance,visible=self.geometry(position,seconds);eirp=self.config['antenna_switch']['eirp_dbm'][self.antenna] if self.antenna is not None else None
  link=self.signal.evaluate(distance,0.,False,source_eirp_dbm=eirp)
  if self.antenna is not None and self.antenna in self.config['antenna_switch']['failed_paths']:link['good']=False
  c=self.config;need=(seconds-self.seconds)*c['transmitter_w'] if c['powered'] else 0.;spent=min(need,self.battery_j)
  supply=c['powered'] and self.battery_j>0 and spent==need
  self.battery_j-=spent;self.used_j+=spent;self.seconds=seconds;good=supply and visible and link['good']
  if 'ccs_subcarrier' in c and (self.subcarrier_inhibited or c['ccs_subcarrier']['stuck_inhibited']):good=False
  self.last_link=dict(**link,visible=visible,distance_m=distance,powered=supply)
  if self.pending is not None:
   self.pending['good'] &= good
   if seconds>=self.pending['arrival_s']:
    p=self.pending;raw=p['raw'].encode('ascii')
    if p['good'] and binascii.crc_hqx(raw,0xffff)==p['crc']:
     self.received+=1;self.last_received=json.loads(raw);self.receive_digest=hashlib.sha256(self.receive_digest+raw).digest()
    else:self.lost+=1
    self.pending=None
  if self.pending is None and seconds+1e-12>=self.next_send and supply and self.battery_j>0:
   self.sent+=1;raw,crc=self.frame(self.sent,seconds,words)
   self.pending=dict(raw=raw.decode('ascii'),crc=crc,good=good,arrival_s=seconds+(len(raw)*8+16)/c['bit_rate']+distance/299792458.)
   self.next_send=seconds+c['period_s']
 def snapshot(self):return dict(**({'ccs_subcarrier':dict(inhibited=self.subcarrier_inhibited or self.config['ccs_subcarrier']['stuck_inhibited'],events=copy.deepcopy(self.subcarrier_events),scope='CCS telemetry modulation only; RF carrier and uplink remain independent')} if 'ccs_subcarrier' in self.config else {}),**({'antenna_switch':dict(selected=self.antenna,events=copy.deepcopy(self.antenna_events),pointing='ideal aligned link; no antenna mechanics qualification')} if self.antenna is not None else {}),seconds=self.seconds,battery_j=self.battery_j,used_j=self.used_j,sent=self.sent,received=self.received,lost=self.lost,pending=copy.deepcopy(self.pending),last_received=copy.deepcopy(self.last_received),last_link=copy.deepcopy(self.last_link),receive_chain_sha256=self.receive_digest.hex(),configuration=copy.deepcopy(self.config),flight_calibrated=False,historical_pcm_format=False,detached_transmitters=False)
def estimate(radius=6378166.):
 return dict(signal=dict(frequency_hz=2.2e9,transponder_eirp_dbm=40.,receiver_gain_dbi=30.,noise_figure_db=3.,noise_temperature_k=290.,bandwidth_hz=100000.,minimum_signal_dbm=-120.,acquire_snr_db=6.,track_snr_db=6.,beamwidth_deg=180.,loss_db=3.,minimum_range_m=1.,provenance='Engineering estimate: omnidirectional test source and ideal ground tracking, not Saturn flight RF calibration'),ground_position_m=[radius+10.,0.,0.],ground_rotation_rad_s=7.292115e-5,surface_radius_m=radius,period_s=1.,bit_rate=9600.,battery_j=4e6,transmitter_w=100.,powered=True,provenance='Explicit synthetic ground station and finite 100 W transmitter supply; deterministic test framing and CRC, no recovered Saturn PCM format or detached-stage radio')
