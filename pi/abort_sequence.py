"""Source-timed abort contacts with explicit estimated redundant timer power.

NASA TN D-7141 p8 specifies canards at11s and docking-ring separation at14s
from abort initiation. Independent volatile timer channels, held outputs and
power-reset behavior here are engineering estimates, not recovered relay data.
"""
import copy,math
class AbortSequence:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)!={'canard_delay_s','tower_delay_s','channels','provenance'}:raise ValueError('Complete abort timer configuration required')
  for key in ('canard_delay_s','tower_delay_s'):
   x=c[key]
   if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite abort delay required')
  if not c['canard_delay_s']<c['tower_delay_s']:raise ValueError('Canard contact must precede tower contact')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit timer power/reset provenance required')
  if not isinstance(c['channels'],dict) or set(c['channels'])!={'1','2'}:raise ValueError('Two explicit independent timer channels required')
  for ch in c['channels'].values():
   if not isinstance(ch,dict) or set(ch)!={'powered','failed'} or any(type(v) is not bool for v in ch.values()):raise ValueError('Explicit timer supply/failure contacts required')
  self.config=copy.deepcopy(c);self.channels={k:dict(**v,started_at=None) for k,v in c['channels'].items()};self.seconds=0.;self.outputs={'canard':False,'tower':False};self.events=[]
 def set_power(self,channel,powered,seconds):
  if type(channel) is not int or channel not in (1,2) or type(powered) is not bool:raise ValueError('Known timer channel and boolean supply required')
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Timer supply change at current boundary required')
  ch=self.channels[str(channel)]
  if ch['powered']!=powered:
   ch['powered']=powered
   if not powered:ch['started_at']=None
   self.events.append(dict(seconds=seconds,event='timer_power_restored' if powered else 'timer_power_lost',channel=channel))
 def advance(self,seconds,abort_contact):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds or type(abort_contact) is not bool:raise ValueError('Monotone timer epoch and physical contact required')
  self.seconds=seconds
  for ch in self.channels.values():
   if not ch['powered'] or ch['failed']:ch['started_at']=None
   elif abort_contact and ch['started_at'] is None:ch['started_at']=seconds
  for name in ('canard','tower'):
   ready=[int(k) for k,ch in self.channels.items() if ch['started_at'] is not None and seconds-ch['started_at']>=self.config[name+'_delay_s']-1e-10]
   if ready and not self.outputs[name]:
    self.outputs[name]=True;self.events.append(dict(seconds=seconds,event=name+'_contact_latched',channels=ready))
 def next_event(self):
  due=[ch['started_at']+self.config[name+'_delay_s'] for ch in self.channels.values() if ch['started_at'] is not None for name in self.outputs if not self.outputs[name]]
  return min((x for x in due if x>self.seconds+1e-12),default=None)
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),seconds=self.seconds,channels=copy.deepcopy(self.channels),outputs=self.outputs.copy(),events=copy.deepcopy(self.events),historical_relay_qualification=False)

def configuration():
 return dict(canard_delay_s=11.,tower_delay_s=14.,channels={str(i):dict(powered=True,failed=False) for i in (1,2)},provenance='NASA TN D-7141 p8 eleven-second canards plus three-second ring delay; independent volatile timers reset on supply loss, held output contacts and boolean timer supplies are explicit engineering estimates')
