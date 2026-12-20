"""Modeled powered interface delivery continuity, not physical sensor calibration."""
import math
GROUPS=('cdu','pipa','asa','asa_gyro')
class Delivery:
 def __init__(self):self.streams={k:dict(samples=0,last_seconds=None) for k in GROUPS};self.seconds=None
 def observe(self,seconds,delivered):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or set(delivered)!=set(GROUPS) or any(type(v) is not bool for v in delivered.values()):raise ValueError('Invalid sensor delivery observation')
  if self.seconds is not None and abs(seconds-self.seconds-.02)>1e-8:raise ValueError('Sensor delivery scheduler discontinuity')
  for k,ok in delivered.items():
   self.streams[k]['samples']=self.streams[k]['samples']+1 if ok else 0
   self.streams[k]['last_seconds']=seconds if ok else None
  self.seconds=seconds
 def snapshot(self):return {k:dict(v) for k,v in self.streams.items()}
def qualified(streams,seconds):
 try:
  return set(streams)==set(GROUPS) and all(type(v['samples']) is int and v['samples']>=50 and type(v['last_seconds']) in (int,float) and math.isfinite(v['last_seconds']) and abs(v['last_seconds']-seconds)<1e-8 for v in streams.values())
 except (TypeError,KeyError,AttributeError,ValueError):return False
