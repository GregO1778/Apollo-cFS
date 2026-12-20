"""Crew THC translation operating and power-recovery flights."""
from ags_combined_faults import CombinedFault
CASES={f'translation-{axis}-{direction}':(index,sign,False) for index,axis in enumerate(('x','y','z')) for direction,sign in (('positive',1),('negative',-1))}
CASES.update({f'translation-{axis}-opposed':(index,0,False) for index,axis in enumerate(('x','y','z'))})
CASES.update({f'translation-{axis}-power-recovery':(index,1,True) for index,axis in enumerate(('x','y','z'))})
class TranslationCase(CombinedFault):
 def __init__(self,name):
  self.name=name;self.base='nominal';self.feedback_faults=None;self.rows=[]
 def before(self,i,plant,session,lm,commands):
  axis,direction,power=CASES[self.name];positive,negative=((7,8),(9,10),(11,12))[axis]
  if i in (700,800,850):
   contact=0o37777 if i!=850 else 0o77777
   if i==700:
    for bit in ((positive,negative) if direction==0 else (positive if direction>0 else negative,)):contact &= ~(1<<(bit-1))
   session.command('LM','input',0o31,contact)
   commands.append(dict(seconds=i/50,event={700:'translation_command',800:'translation_center',850:'translation_release'}[i],input31=contact))
  if power and i in (720,740):
   plant.atca_power(i==740)
   commands.append(dict(seconds=i/50,event='translation_power_restore' if i==740 else 'translation_power_loss'))
  if i==875:commands.append(dict(seconds=i/50,event='translation_hold_readback',word=session.memory(0o400)))
 def record(self,plant,lm,ags,feedback):
  super().record(plant,lm,ags,feedback)
  self.rows[-1].update(body_rate_rad_s=plant.rate[:],position_m=plant.position[:],velocity_m_s=plant.velocity[:])
