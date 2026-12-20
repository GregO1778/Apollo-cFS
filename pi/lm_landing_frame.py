"""Landing stable-member frame for Luminary's descent guidance.

LUNAR_LANDING_GUIDANCE_EQUATIONS labels UNFC/2 X vertical, Y out of
plane, and Z horizontal in its force limiting logic. Supply mission vectors;
this frame constructor does not supply an ephemeris or flight calibration.
"""
import math
from reference_frames import vector,quaternion
from rigid_body import cross

def landing_frame(position_m,downrange_direction):
 x=vector(position_m,3,'Landing position');n=math.hypot(*x)
 if n<=0:raise ValueError('Nonzero landing position required')
 x=[a/n for a in x];z=vector(downrange_direction,3,'Downrange direction')
 projection=sum(a*b for a,b in zip(x,z));z=[a-projection*b for a,b in zip(z,x)];n=math.hypot(*z)
 if n<1e-10:raise ValueError('Downrange direction must have a horizontal component')
 z=[a/n for a in z];y=cross(z,x)
 m=[[x[i],y[i],z[i]] for i in range(3)]
 tr=sum(m[i][i] for i in range(3))
 if tr>0:
  s=math.sqrt(tr+1)*2;q=[s/4,(m[2][1]-m[1][2])/s,(m[0][2]-m[2][0])/s,(m[1][0]-m[0][1])/s]
 else:
  i=max(range(3),key=lambda i:m[i][i]);j=(i+1)%3;k=(i+2)%3
  s=math.sqrt(1+m[i][i]-m[j][j]-m[k][k])*2;q=[0.,0.,0.,0.]
  q[0]=(m[k][j]-m[j][k])/s;q[i+1]=s/4;q[j+1]=(m[j][i]+m[i][j])/s;q[k+1]=(m[k][i]+m[i][k])/s
 return dict(stable_to_inertial=quaternion(q),axes_inertial=dict(vertical=x,out_of_plane=y,downrange=z),historical_frame_verified=False)
