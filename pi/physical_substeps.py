"""Physical substeps within one unchanged original-computer scheduler slice."""
import math

def advance(plant,dt,ags_discretes,lm_state,*,parts=1,observe=None):
 if type(parts) is not int or parts not in (1,2,4,5,10,20):raise ValueError('Supported physical subdivision required')
 if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Physical slice must be at most 20 ms')
 if observe is not None and not callable(observe):raise ValueError('Physical observer must be callable')
 start=plant.elapsed;totals=None
 for i in range(parts):
  before=plant.elapsed;signal=plant.step(dt/parts,ags_discretes,lm_state)
  if abs(plant.elapsed-(start+(i+1)*dt/parts))>1e-8:raise ValueError('Physical substep clock discontinuity')
  if totals is None:totals=dict(signal);totals.update({k:list(signal[k]) for k in ('pipa','asa','asa_gyro')})
  else:
   for k in ('pipa','asa','asa_gyro'):totals[k]=[a+b for a,b in zip(totals[k],signal[k])]
   for k,v in signal.items():
    if k not in ('pipa','asa','asa_gyro'):totals[k]=v
  if observe is not None:observe(i,before,plant,signal)
 return totals
