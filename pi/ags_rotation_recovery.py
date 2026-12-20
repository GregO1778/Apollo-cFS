"""Retained original-computer rotational-matrix crew operating and recovery flights."""
import itertools
from ags_combined_faults import CombinedFault
CASES={'rotation-'+''.join('p' if d>0 else 'n' if d<0 else 'z' for d in directions):directions for directions in itertools.product((-1,0,1),repeat=3)}
class RotationCase(CombinedFault):
 def __init__(self,name):
  self.name=name;self.base='nominal';self.feedback_faults=None;self.rows=[];self.crew_contact=None
 def before(self,i,plant,session,lm,commands):
  if i in (700,800,900,1000,1100,1200,1300,1400):
   sign={700:1,900:-1,1100:1,1200:-1}.get(i,0);contact=0o37777 if i!=1400 else 0o77777
   for (pos,neg),direction in zip(((5,6),(1,2),(3,4)),CASES[self.name]):
    if sign:
     for bit in ((pos,neg) if direction==0 else (pos if sign*direction>0 else neg,)):contact &= ~(1<<(bit-1))
   session.command('LM','input',0o31,contact)
   commands.append(dict(seconds=i/50,event='rotation_crew_contact',input31=contact,sign=sign))
  if i in (1120,1140):
   if i==1120:self.crew_contact=lm['channel32']
   contact=self.crew_contact&~255 if i==1120 else self.crew_contact
   session.command('LM','input',0o32,contact)
   commands.append(dict(seconds=i/50,event='rotation_isolate' if i==1120 else 'rotation_restore',channel32=contact))
  if i in (1220,1240):
   plant.atca_power(i==1240)
   commands.append(dict(seconds=i/50,event='rotation_power_restore' if i==1240 else 'rotation_power_loss'))
  if i in (875,1475):commands.append(dict(seconds=i/50,event='rotation_hold_readback',word=session.memory(0o400)))
 def record(self,plant,lm,ags,feedback):
  super().record(plant,lm,ags,feedback)
  self.rows[-1].update(body_rate_rad_s=plant.rate[:],position_m=plant.position[:],velocity_m_s=plant.velocity[:])
