"""Explicit count-domain radar error/delay bench; no flight calibration inferred."""
import copy
import math
import random
from collections import deque

SELECTIONS=(1,2,4,5,6,7)
class RadarElectronics:
 def __init__(self,c):
  keys={'sample_period_s','latency_s','max_age_s','bias_counts','scale_error','noise_std_counts','seed','provenance'}
  if not isinstance(c,dict) or set(c)!=keys:raise ValueError('Complete radar electronics configuration required')
  for k in ('sample_period_s','latency_s','max_age_s'):
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]):raise ValueError('Finite radar timing required')
  if not .001<=c['sample_period_s']<=1 or not 0<=c['latency_s']<=10 or not c['latency_s']<=c['max_age_s']<=20:raise ValueError('Radar timing outside bench limits')
  if type(c['seed']) is not int or not 0<=c['seed']<2**32:raise ValueError('Unsigned 32-bit noise seed required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Radar calibration provenance required')
  for k,limit in (('bias_counts',32767),('scale_error',.1),('noise_std_counts',32767)):
   if not isinstance(c[k],dict) or set(c[k])-{str(i) for i in SELECTIONS}:raise ValueError('Invalid radar calibration channel')
   for value in c[k].values():
    if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>limit or k=='noise_std_counts' and value<0:raise ValueError('Radar error outside bench limits')
  self.config=copy.deepcopy(c);self.rng=random.Random(c['seed']);self.pending=deque();self.last_time=None;self.sampled=None;self.delivered=None;self.held=None;self.count=0
 def update(self,seconds,samples):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.last_time is not None and seconds<self.last_time:raise ValueError('Radar time must be finite and monotonic')
  self.last_time=seconds;c=self.config
  if self.sampled is None or seconds-self.sampled+1e-12>=c['sample_period_s']:
   result=copy.deepcopy(samples)
   for s in result:
    if s['good']:
     k=str(s['selection']);sigma=c['noise_std_counts'].get(k,0)
     # Count-domain electronics errors act after the ideal quantizer. Range-scale
     # selection and Doppler bias counts are intentionally included in this domain.
     value=s['word']*(1+c['scale_error'].get(k,0))+c['bias_counts'].get(k,0)+(self.rng.gauss(0,sigma) if sigma else 0)
     s['good']=math.isfinite(value) and 0<=value<=32767;s['word']=int(math.floor(value+.5)) if s['good'] else 0
   self.pending.append((seconds,result));self.sampled=seconds;self.count+=1
  while self.pending and self.pending[0][0]+c['latency_s']<=seconds+1e-12:
   self.delivered,self.held=self.pending.popleft()
  if self.held is None or seconds-self.delivered>c['max_age_s']+1e-12:
   return [dict(command='radar_sample',selection=i,word=0,good=False,high_scale=False) for i in SELECTIONS]
  return copy.deepcopy(self.held)
 def invalidate(self,selections):
  if not isinstance(selections,(tuple,list)) or any(type(i)is not int or i not in SELECTIONS for i in selections):raise ValueError('Valid radar selection list required')
  # A physical supply loss cannot leave previously queued measurements valid.
  # Keep the unrelated radar group, its sample clock and noise stream intact.
  for samples in ([self.held] if self.held is not None else [])+[rows for _,rows in self.pending]:
   for row in samples:
    if row['selection'] in selections:row['good']=False;row['word']=0
 def snapshot(self):
  return dict(configuration=copy.deepcopy(self.config),sample_count=self.count,last_sample_seconds=self.sampled,delivered_sample_seconds=self.delivered,queued_samples=len(self.pending),flight_calibration_verified=False,error_domain='encoded counts after ideal quantization')
