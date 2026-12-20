"""Finite, piecewise-linear solid-motor impulse; explicit configured estimates."""
import math
class ThrustProfile:
 def __init__(self,config):
  if not isinstance(config,dict) or set(config)!={'rows','provenance'} or not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Explicit thrust profile and provenance required')
  rows=config['rows']
  if not isinstance(rows,list) or len(rows)<3:raise ValueError('At least three thrust samples required')
  for row in rows:
   if not isinstance(row,list) or len(row)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in row):raise ValueError('Nonnegative finite time and thrust required')
  if rows[0]!=[0.,0.] or rows[-1][1]!=0 or any(a[0]>=b[0] for a,b in zip(rows,rows[1:])):raise ValueError('Ordered zero-ended finite burn required')
  self.rows=[r[:] for r in rows];self.duration=rows[-1][0];self.total=self.cumulative(self.duration)
  if not math.isfinite(self.total) or self.total<=0:raise ValueError('Positive finite motor impulse required')
 def cumulative(self,time):
  if type(time) not in (int,float) or not math.isfinite(time) or time<0:raise ValueError('Nonnegative finite motor time required')
  result=0.
  for a,b in zip(self.rows,self.rows[1:]):
   elapsed=max(0.,min(time,b[0])-a[0]);slope=(b[1]-a[1])/(b[0]-a[0]);result+=a[1]*elapsed+.5*slope*elapsed*elapsed
   if time<=b[0]:break
  return result
 def impulse(self,start,dt):
  if type(dt) not in (int,float) or not math.isfinite(dt) or dt<=0:raise ValueError('Positive finite interval required')
  return self.cumulative(start+dt)-self.cumulative(start)
