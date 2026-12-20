"""Explicit axisymmetric antenna-pattern samples, interpolated in decibels."""
import copy,math
class AntennaPattern:
 def __init__(self,config):
  if not isinstance(config,dict) or set(config)!={'angle_deg','relative_gain_db','provenance'}:raise ValueError('Pattern angles, relative gains and provenance required')
  a=config['angle_deg'];g=config['relative_gain_db']
  if not isinstance(a,list) or not isinstance(g,list) or not 2<=len(a)<=4096 or len(a)!=len(g):raise ValueError('Matching bounded antenna pattern arrays required')
  if any(type(x) not in (float,int) or not math.isfinite(x) for x in a+g):raise ValueError('Finite pattern samples required')
  if a[0]!=0 or a[-1]!=180 or any(y<=x for x,y in zip(a,a[1:])):raise ValueError('Strictly increasing full-angle pattern from 0 to 180 required')
  if g[0]!=0 or any(not -300<=x<=0 for x in g):raise ValueError('Pattern gains must be nonpositive dB relative to boresight')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Pattern provenance required')
  self.config=copy.deepcopy(config)
 def loss(self,angle):
  if type(angle) not in (float,int) or not math.isfinite(angle) or not 0<=angle<=180:raise ValueError('Pattern angle outside 0 to 180 degrees')
  import bisect
  a=self.config['angle_deg'];g=self.config['relative_gain_db'];i=min(len(a)-2,max(0,bisect.bisect_right(a,angle)-1))
  return -(g[i]+(g[i+1]-g[i])*(angle-a[i])/(a[i+1]-a[i]))
