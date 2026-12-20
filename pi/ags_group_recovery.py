"""Retained original-computer individual jet-group isolation during combined rotation/translation flights."""
from ags_combined_faults import CombinedFault
CASES={'group-recovery-1-p0': (0, 1, 0, 1, 1, 0), 'group-recovery-1-p1': (0, 1, 0, 1, 1, 1), 'group-recovery-2-p0': (0, 1, 0, -1, 2, 0), 'group-recovery-2-p1': (0, 1, 0, -1, 2, 1), 'group-recovery-3-p0': (0, 1, 0, 1, 3, 0), 'group-recovery-3-p1': (0, 1, 0, 1, 3, 1), 'group-recovery-4-p0': (0, 1, 0, 1, 4, 0), 'group-recovery-4-p1': (0, 1, 0, 1, 4, 1), 'group-recovery-5-p0': (0, 1, 0, 1, 5, 0), 'group-recovery-5-p1': (0, 1, 0, 1, 5, 1), 'group-recovery-6-p0': (0, 1, 0, 1, 6, 0), 'group-recovery-6-p1': (0, 1, 0, 1, 6, 1), 'group-recovery-7-p0': (0, 1, 0, -1, 7, 0), 'group-recovery-7-p1': (0, 1, 0, -1, 7, 1), 'group-recovery-8-p0': (0, 1, 0, 1, 8, 0), 'group-recovery-8-p1': (0, 1, 0, 1, 8, 1)}
class GroupRecoveryCase(CombinedFault):
 def __init__(self,name):
  self.name=name;self.base='nominal';self.feedback_faults=None;self.rows=[];self.crew_contact=None
 def before(self,i,plant,session,lm,commands):
  if i in (700,800,900,1000,1100,1200,1300,1400):
   sign={700:1,900:-1,1100:1,1200:-1}.get(i,0);contact=0o37777 if i!=1400 else 0o77777
   ra,rs,ta,ts,group,phase=CASES[self.name]
   if sign:
    for (pos,neg),direction in ((((5,6),(1,2),(3,4))[ra],rs),(((7,8),(9,10),(11,12))[ta],ts)):
     contact &= ~(1<<((pos if sign*direction>0 else neg)-1))
   session.command('LM','input',0o31,contact)
   commands.append(dict(seconds=i/50,event='coupled_crew_contact',input31=contact,sign=sign))
  start=1120+CASES[self.name][5];stop=1140+CASES[self.name][5]
  if i in (start,stop):
   if i==start:self.crew_contact=lm['channel32']
   contact=self.crew_contact&~(1<<(CASES[self.name][4]-1)) if i==start else self.crew_contact
   session.command('LM','input',0o32,contact)
   commands.append(dict(seconds=i/50,event='coupled_isolate' if i==start else 'coupled_restore',channel32=contact))
  if i in (1220,1240):
   plant.atca_power(i==1240)
   commands.append(dict(seconds=i/50,event='coupled_power_restore' if i==1240 else 'coupled_power_loss'))
  if i in (875,1475):commands.append(dict(seconds=i/50,event='coupled_hold_readback',word=session.memory(0o400)))
 def record(self,plant,lm,ags,feedback):
  super().record(plant,lm,ags,feedback)
  self.rows[-1].update(body_rate_rad_s=plant.rate[:],position_m=plant.position[:],velocity_m_s=plant.velocity[:])
