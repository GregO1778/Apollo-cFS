"""S-IVB006 armed point-level cutoff; explicit estimated sensing and delay.

Thresholds, wet/dry faults, cutoff placement and delay are caller data. This
is not a recovered probe calibration. Cutoff is latched; supply recovery cannot
clear it, and a low indication must persist throughout the declared delay.
"""
import copy,math
COMMANDS={0o6}
class SivbPointLevel:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)!={'fuel_kg','oxidizer_kg','delay_s','powered','failed_arm','stuck','provenance'}:raise ValueError('Complete point-level definition required')
  if all(c[n] is None for n in ('fuel_kg','oxidizer_kg')):raise ValueError('At least one point sensor required')
  for n in ('fuel_kg','oxidizer_kg','delay_s'):
   v=c[n]
   if n!='delay_s' and v is None:continue
   if type(v) not in (int,float) or not math.isfinite(v) or v<0:raise ValueError('Finite point-level threshold and delay required')
  if any(type(c[n]) is not bool for n in ('powered','failed_arm')) or not isinstance(c['stuck'],dict) or set(c['stuck'])!={'fuel','oxidizer'} or any(x not in ('healthy','wet','dry') for x in c['stuck'].values()):raise ValueError('Explicit point-level hardware states required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Point-level provenance required')
  self.config=copy.deepcopy(c);self.armed=False;self.due=None;self.tripped=False;self.seconds=0.;self.events=[];self.sensed=dict(fuel=False,oxidizer=False)
 def command(self,address,seconds):
  if type(address) is not int or address not in COMMANDS:return False
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact point-level selector epoch required')
  if self.config['powered'] and not self.config['failed_arm']:self.armed=True
  self.events.append(dict(seconds=seconds,address=address,armed=self.armed));return True
 def advance(self,seconds,fuel,oxidizer,cutoff_enabled):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001 or type(cutoff_enabled) is not bool:raise ValueError('Bounded point-level time and cutoff authorization required')
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (fuel,oxidizer)):raise ValueError('Finite point-level liquid inventories required')
  c=self.config;self.seconds=seconds
  for n,v in (('fuel',fuel),('oxidizer',oxidizer)):
   threshold=c[n+'_kg'];mode=c['stuck'][n]
   self.sensed[n]=threshold is not None and (mode=='dry' or mode=='healthy' and v<=threshold)
  low=c['powered'] and self.armed and cutoff_enabled and any(self.sensed.values())
  if not low:self.due=None
  elif not self.tripped:
   if self.due is None:self.due=seconds+c['delay_s']
   if seconds+1e-12>=self.due:self.tripped=True;self.due=None;self.events.append(dict(seconds=seconds,event='point_level_cutoff'))
  return self.tripped
 def snapshot(self):return dict(seconds=self.seconds,armed=self.armed,sensed_low=dict(self.sensed),cutoff_due_s=self.due,tripped=self.tripped,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
