"""Synthetic ground prediction for a +Z J2 Earth fixture; not a flight load.

Independent RK4 implementation, used only to prepare original P27 inputs.
Never sets the physical plant. Assumes unpowered coast and no third bodies.
"""
import math

def predict(position,velocity,seconds,mu,radius,j2,step=.5):
 values=[*position,*velocity,seconds,mu,radius,j2,step]
 if len(position)!=3 or len(velocity)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in values):
  raise ValueError('Finite state and constants required')
 if not 0<=seconds<=600 or mu<=0 or radius<=0 or not 0<step<=1 or not 0<=j2<.01:
  raise ValueError('Ground prediction outside bounded Earth fixture')
 def derivative(y):
  r=math.hypot(*y[:3])
  if r<=radius:raise ValueError('Ground prediction entered reference surface')
  z2=(y[2]/r)**2;q=1.5*j2*(radius/r)**2;base=-mu/r**3
  return y[3:]+[base*y[0]*(1+q*(1-5*z2)),base*y[1]*(1+q*(1-5*z2)),base*y[2]*(1+q*(3-5*z2))]
 y=list(position)+list(velocity);n=max(1,math.ceil(seconds/step));dt=seconds/n
 for _ in range(n):
  a=derivative(y);b=derivative([v+dt*k/2 for v,k in zip(y,a)])
  c=derivative([v+dt*k/2 for v,k in zip(y,b)]);d=derivative([v+dt*k for v,k in zip(y,c)])
  y=[v+dt*(ka+2*kb+2*kc+kd)/6 for v,ka,kb,kc,kd in zip(y,a,b,c,d)]
 return dict(position_m=y[:3],velocity_m_s=y[3:])
