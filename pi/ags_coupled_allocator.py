"""Estimated joint manual RHC/THC allocation; bounded sixteen-valve search.

Translation keeps the existing two-jet minimum. Unrequested axes have zero
net force. Among feasible valve unions, select torque along rate error with
the existing deadband, then prefer fewer valves. No physical state is set.
"""
from functools import lru_cache
from rigid_body import cross

@lru_cache(maxsize=64)
def _candidates(jets,translation):
 if len(jets)>16:raise ValueError('At most sixteen ATCA output valves are supported')
 minimum=[2*max((d*j[2]*j[3][k] for j in jets),default=0.) if d else 0. for k,d in enumerate(translation)]
 if any(d and minimum[k]<=0 for k,d in enumerate(translation)):return ()
 moments=[cross(j[4],[j[2]*v for v in j[3]]) for j in jets]
 # Keep the established two-jet torque authority for the minimum-hold pulse.
 limits=[2*max((abs(t[k]) for t in moments),default=0.) for k in range(3)]
 states=[((0.,0.,0.),(0.,0.,0.),(0,0),0)];answer=[]
 for channel,bit,thrust,direction,location in jets:
  jf=tuple(thrust*x for x in direction);jt=cross(location,jf);extra=[]
  for force,torque,words,count in states:
   f=tuple(x+y for x,y in zip(force,jf));t=tuple(x+y for x,y in zip(torque,jt));out=list(words);out[channel-5]|=1<<(bit-1)
   extra.append((f,t,tuple(out),count+1))
  states.extend(extra)
 for force,torque,words,count in states:
  if all((d*force[k]>=minimum[k]-1e-7) if d else abs(force[k])<1e-7 for k,d in enumerate(translation)):
   answer.append((torque,words,count,sum(abs(x) for x in force)))
 if not answer:return ()
 # Translation itself has a lever-arm moment. Bound added control torque,
 # not that unavoidable baseline moment, or some rotations lose authority.
 baseline=min(answer,key=lambda c:(c[2],sum(t*t for t in c[0]),c[3],c[1]))[0]
 return tuple(c for c in answer if all(abs(c[0][k]-baseline[k])<=limits[k]+1e-7 for k in range(3)))

def allocate(jets,translation,demands,deadband):
 geometry=tuple((j['channel'],j['bit'],j['thrust_n'],tuple(j['direction_body']),tuple(j['location_body_m'])) for j in jets)
 candidates=_candidates(geometry,tuple(translation))
 if not candidates:return [0,0]
 def objective(c):
  torque,words,count,force=c
  score=sum(d*t for d,t in zip(demands,torque))-deadband*sum(abs(t) for t in torque)
  return round(score,12),-count,-force,-words[0],-words[1]
 return list(max(candidates,key=objective)[1])
