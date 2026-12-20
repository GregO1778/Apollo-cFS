"""Original-flight crew RHC operating cases; estimated ATCA rate dynamics."""
from ags_combined_faults import CombinedFault
CASES={f'operating-{axis}-{direction}':(index,sign) for index,axis in enumerate(('roll','pitch','yaw')) for direction,sign in (('positive',1),('negative',-1))}
CASES.update({'operating-opposed-contacts':(1,0),'operating-manual-power-recovery':(1,1)})
class OperatingCase(CombinedFault):
 def __init__(self,name):
  self.name=name;self.base='nominal';self.feedback_faults=None;self.rows=[]
 def before(self,i,plant,session,lm,commands):
  axis,direction=CASES[self.name];positive,negative=((5,6),(1,2),(3,4))[axis]
  if i in (700,800,850):
   contact=0o37777 if i!=850 else 0o77777
   if i==700:
    for bit in ((positive,negative) if direction==0 else (positive if direction>0 else negative,)):contact &= ~(1<<(bit-1))
   session.command('LM','input',0o31,contact)
   commands.append(dict(seconds=i/50,event={700:'manual_rate_takeover',800:'manual_rate_center',850:'manual_rate_release'}[i],input31=contact))
  if self.name=='operating-manual-power-recovery' and i in (720,740):
   plant.atca_power(i==740)
   commands.append(dict(seconds=i/50,event='manual_power_restore' if i==740 else 'manual_power_loss'))
  if i==875:commands.append(dict(seconds=i/50,event='operating_original_hold_readback',word=session.memory(0o400)))
 def record(self,plant,lm,ags,feedback):
  super().record(plant,lm,ags,feedback)
  self.rows[-1]['body_rate_rad_s']=plant.rate[:]
