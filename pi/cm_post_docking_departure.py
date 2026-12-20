"""Estimated crew-controlled withdrawal of the actual docked CM/LM pair.

Original Artemis selects the RCS jets; external perfect relative observations
supply crew translation contacts. No state reload, refueling or historical claim.
"""
import math
from cm_terminal_braking import braking_input

def execute(cm,active,advance,progress=None):
 p,t,j=active.cm,active.target,active.joint
 if j.phase!='hard_docked' or len(j.ring_latches)!=12 or not all(j.ring_latches) or j.fault:raise ValueError('Healthy physical hard dock required')
 if cm.status()['dsky']['program']!='00':raise ValueError('Original P00 required before crew withdrawal')
 if p.sps is not None and p.sps.command:raise ValueError('SPS must be off before release')
 if p.fault or getattr(t,'fault',None) or active.link.fault or abs(p.seconds-t.seconds)>1e-8 or p.rcs.fuel<50 or math.dist(p.position,t.position)<4.9:
  raise ValueError('Healthy synchronized bodies and withdrawal reserve required')
 before=dict(cm=p.snapshot(),lm=t.snapshot(),link=active.link.snapshot());rows=[];checks={};error=None
 j.release(p.seconds)
 checks['release_preserves_bodies']=p.snapshot()==before['cm'] and t.snapshot()==before['lm']
 try:
  while p.seconds-before['cm']['seconds']<600:
   if p.fault or getattr(t,'fault',None) or active.link.fault or p.rcs.fuel<50:raise ValueError('Withdrawal fault or RCS reserve')
   if p.sps is not None and p.sps.command:raise ValueError('SPS must remain off beside LM')
   if cm.status()['dsky']['program']!='00':raise ValueError('Original CM left P00 during crew withdrawal')
   delta=[a-b for a,b in zip(p.position,t.position)];distance=math.hypot(*delta)
   if distance<4.9:raise ValueError('Withdrawal recontact envelope violated')
   if distance>=200:break
   direction=[x/distance for x in delta];target=[v+x for v,x in zip(t.velocity,direction)]
   choice=braking_input(p.velocity,target,p.body.attitude,deadband=.05)
   cm.lib.cpu_input(0o31,choice['channel31']);advance(.2)
   if len(rows)%100==0 and progress:progress(dict(name='post_docking_withdrawal',seconds=p.seconds,range_m=distance,fuel_kg=p.rcs.fuel))
   rows.append(dict(seconds=p.seconds,range_m=distance,channel31=choice['channel31'],fuel_kg=p.rcs.fuel))
  else:raise ValueError('Withdrawal exceeded 600-second envelope')
 except Exception as exc:error=str(exc)
 finally:cm.lib.cpu_input(0o31,0o37777)
 if error is None:advance(10.)
 end=dict(cm=p.snapshot(),lm=t.snapshot(),link=active.link.snapshot());delta=[a-b for a,b in zip(p.position,t.position)];distance=math.hypot(*delta)
 closing=sum(x*(a-b) for x,a,b in zip(delta,p.velocity,t.velocity))/distance
 checks.update(released=j.phase=='released' and not any(j.ring_latches),clearance=distance>=200 and closing>0,
  original_rcs_used=p.rcs.fuel<before['cm']['rcs']['fuel_kg'],finite_reserve=p.rcs.fuel>=50,
  retained_lm_aps=t.fuel==before['lm']['fuel_kg'],shared_clock=abs(p.seconds-t.seconds)<1e-8 and end['link']['cm_cycles']==end['link']['lm_cycles'],
  continuous_flight=p.seconds>before['cm']['seconds'] and end['link']['boundaries']>before['link']['boundaries'],
  healthy=not p.fault and not getattr(t,'fault',None) and not active.link.fault and error is None)
 return dict(passed=all(checks.values()),checks=checks,before=before,after=end,joint=j.snapshot(),rows=rows,error=error,
             historical_validation=False,limitation='Estimated 200 m outward clearance and crew velocity policy; SPS plume clearance and return targeting are not qualified')
