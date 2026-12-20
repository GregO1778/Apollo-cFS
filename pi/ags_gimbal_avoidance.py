"""Bounded engineering crew maneuver to preserve the existing IMU envelope.

Uses original LM hand-controller contacts and physical ATCA/RCS response. Never
changes attitude, rates, stable-member orientation, fuel, or computer memory.
"""
from reference_frames import gimbal_angles,advance

def maneuver(plant,session,state):
 start_angle=gimbal_angles(plant.attitude,plant.stable)[2]
 if abs(start_angle)<=.75:return None
 def snapshot():return dict(seconds=plant.elapsed,body=plant.attitude[:],stable=plant.stable[:],rate=plant.rate[:],middle=gimbal_angles(plant.attitude,plant.stable)[2])
 before=snapshot();commands=[]
 def contact(word):
  if state('LM')['input31']!=word:
   session.command('LM','input',0o31,word);commands.append(dict(seconds=plant.elapsed,input31=state('LM')['input31']))
 for _ in range(500):
  middle=gimbal_angles(plant.attitude,plant.stable)[2]
  if abs(middle)<=.6:break
  gradients=[]
  for axis in (1,2):
   unit=[0.,0.,0.];unit[axis]=1.
   gradients.append((gimbal_angles(advance(plant.attitude,unit,1e-5),plant.stable)[2]-middle)/1e-5)
  axis=1+max(range(2),key=lambda i:abs(gradients[i]));sign=-1 if middle*gradients[axis-1]>0 else 1
  bit={(1,1):1,(1,-1):2,(2,1):3,(2,-1):4}[axis,sign]
  contact(0o37777&~(1<<(bit-1)));session.advance(.02)
 else:raise ValueError('Crew gimbal-avoidance maneuver did not reach its target')
 contact(0o37777)
 for _ in range(250):
  if max(abs(x) for x in plant.rate)<.003:break
  session.advance(.02)
 else:raise ValueError('Crew gimbal-avoidance rates did not settle')
 after=snapshot()
 if abs(after['middle'])>.62:raise ValueError('Crew gimbal-avoidance overshoot')
 return dict(before=before,after=after,commands=commands,seconds=after['seconds']-before['seconds'],engineering_estimate=True)
