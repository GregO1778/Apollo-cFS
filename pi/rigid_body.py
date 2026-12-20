"""Rigid-body mechanics with explicit fixed-COM propellant outflow.

Scalar-first body-to-inertial quaternion, body angular rates and torques.
No flight-calibrated mass properties are inferred.
"""
import math
from reference_frames import vector,quaternion,rotate,multiply

def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def mv(a,b):return [dot(row,b) for row in a]
def plus(a,b):return [x+y for x,y in zip(a,b)]
def scaled(a,s):return [x*s for x in a]
def tensor(value):
 if not isinstance(value,(list,tuple)) or len(value)!=3:raise ValueError('Three by three inertia tensor required')
 a=[vector(row,3,'Inertia row') for row in value]
 scale=max(abs(x) for row in a for x in row)
 if not scale or any(abs(a[i][j]-a[j][i])>1e-12*scale for i in range(3) for j in range(3)):raise ValueError('Symmetric positive definite inertia required')
 # Cholesky both verifies positive definiteness and avoids a dependency on numpy.
 l=[[0.]*3 for _ in range(3)]
 for i in range(3):
  for j in range(i+1):
   v=a[i][j]-sum(l[i][k]*l[j][k] for k in range(j))
   if i==j:
    if not math.isfinite(v) or v<=scale*1e-12:raise ValueError('Inertia is singular or not positive definite')
    l[i][j]=math.sqrt(v)
   else:l[i][j]=v/l[j][j]
 return a,l

def solve(l,b):
 y=[0.]*3;x=[0.]*3
 for i in range(3):y[i]=(b[i]-sum(l[i][k]*y[k] for k in range(i)))/l[i][i]
 for i in range(2,-1,-1):x[i]=(y[i]-sum(l[k][i]*x[k] for k in range(i+1,3)))/l[i][i]
 return x

def parallel_axis(mass,offset):
 rr=dot(offset,offset)
 return [[mass*((rr if i==j else 0)-offset[i]*offset[j]) for j in range(3)] for i in range(3)]

def assembly_inertia(retained_mass,released_mass,retained_inertia,released_inertia,separation):
 for m in (retained_mass,released_mass):
  if type(m) not in (int,float) or not math.isfinite(m) or m<=0:raise ValueError('Positive component mass required')
 physical_inertia(retained_inertia);physical_inertia(released_inertia)
 a,_=tensor(retained_inertia);b,_=tensor(released_inertia);d=vector(separation,3,'COM separation')
 reduced=retained_mass*released_mass/(retained_mass+released_mass);p=parallel_axis(reduced,d)
 return tensor([[a[i][j]+b[i][j]+p[i][j] for j in range(3)] for i in range(3)])[0]

class RigidBody:
 def __init__(self,inertia,attitude,rate):
  physical_inertia(inertia)
  self.inertia,self.factor=tensor(inertia);self.attitude=quaternion(attitude);self.rate=vector(rate,3,'Angular rate')
 def acceleration(self,rate,torque):
  return solve(self.factor,plus(torque,scaled(cross(rate,mv(self.inertia,rate)),-1)))
 def step(self,dt,torque):
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Rigid-body slice must be at most 20 ms')
  torque=vector(torque,3,'Body torque')
  def f(y):return scaled(multiply(y[:4],[0,*y[4:]]),.5)+self.acceleration(y[4:],torque)
  y=self.attitude+self.rate;k1=f(y);k2=f(plus(y,scaled(k1,dt/2)));k3=f(plus(y,scaled(k2,dt/2)));k4=f(plus(y,scaled(k3,dt)))
  z=[y[i]+dt*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6 for i in range(7)]
  norm=math.sqrt(dot(z[:4],z[:4]))
  if not norm or not math.isfinite(norm) or not all(math.isfinite(v) for v in z):raise ValueError('Non-finite rigid-body solution')
  self.attitude=scaled(z[:4],1/norm);self.rate=z[4:]
 def step_mass_flow(self,dt,torque,end_inertia,*,removed_inertia=None):
  """Linear inertia loss with co-rotating distributed outflow.

  The escaping material carries I_dot*omega, cancelling the inertia-derivative
  term in the retained body's Euler equation. No nozzle transport, slosh or
  jet-damping model is implied. COM and principal body axes stay fixed.
  """
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Rigid-body slice must be at most 20 ms')
  physical_inertia(end_inertia)
  torque=vector(torque,3,'Body torque');end,factor=tensor(end_inertia)
  start=self.inertia
  loss=[[start[i][j]-end[i][j] for j in range(3)] for i in range(3)]
  if removed_inertia is not None:
   # A tiny valve tail subtracts nearly equal mission-scale tensors. Preserve
   # the independently calculated material tensor instead of validating the
   # cancellation noise as if it described a new physical mass distribution.
   loss=physical_inertia(removed_inertia,allow_zero=True)
   tolerance=8*math.ulp(max(abs(x) for row in start+end for x in row))
   if any(abs((start[i][j]-end[i][j])-loss[i][j])>tolerance for i in range(3) for j in range(3)):
    raise ValueError('Removed material inertia disagrees with retained inertia')
  physical_inertia(loss,allow_zero=True)
  def f(y,t):
   inertia=[[start[i][j]-t*loss[i][j] for j in range(3)] for i in range(3)]
   _,l=tensor(inertia);w=y[4:7]
   alpha=solve(l,plus(torque,scaled(cross(w,mv(inertia,w)),-1)))
   # Integrate angular momentum exported in inertial coordinates.
   q=scaled(y[:4],1/math.sqrt(dot(y[:4],y[:4])))
   flux=rotate(q,scaled(mv(loss,w),1/dt))
   return scaled(multiply(y[:4],[0,*w]),.5)+alpha+flux
  y=self.attitude+self.rate+[0.,0.,0.]
  k1=f(y,0);k2=f(plus(y,scaled(k1,dt/2)),.5);k3=f(plus(y,scaled(k2,dt/2)),.5);k4=f(plus(y,scaled(k3,dt)),1)
  z=[y[i]+dt*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6 for i in range(10)]
  norm=math.sqrt(dot(z[:4],z[:4]))
  if not norm or not math.isfinite(norm) or not all(math.isfinite(v) for v in z):raise ValueError('Non-finite mass-flow solution')
  self.attitude=scaled(z[:4],1/norm);self.rate=z[4:7]
  self.inertia=end;self.factor=factor
  self.last_outflow_angular_momentum= z[7:]
 def snapshot(self):
  momentum=mv(self.inertia,self.rate)
  result=dict(body_to_inertial=self.attitude[:],body_rate_rad_s=self.rate[:],inertia_kg_m2=[row[:] for row in self.inertia],angular_momentum_inertial_kg_m2_s=rotate(self.attitude,momentum),rotational_energy_j=.5*dot(self.rate,momentum),model='fixed-inertia Euler equations with RK4 attitude integration',flight_calibration_verified=False)
  if hasattr(self,'last_outflow_angular_momentum'):
   result['model']='variable-inertia Euler equations; fixed COM, co-rotating distributed outflow'
   result['last_outflow_angular_momentum_inertial_kg_m2_s']=self.last_outflow_angular_momentum[:]
  return result

def separate(retained_mass,released_mass,retained_inertia,released_inertia,com_separation_body_m,application_point_body_m,impulse_body_n_s,position,velocity,attitude,rate):
 """An internal equal/opposite impulse at one common application point.

 Separation vector points from retained COM to released COM. Application point
 is relative to the pre-release combined COM, in the shared body axes.
 Both components initially share rigid rotation. No external impulse is added.
 """
 combined=assembly_inertia(retained_mass,released_mass,retained_inertia,released_inertia,com_separation_body_m)
 q=quaternion(attitude);w=vector(rate,3,'Angular rate');p=vector(position,3,'Position');v=vector(velocity,3,'Velocity')
 d=vector(com_separation_body_m,3,'COM separation');point=vector(application_point_body_m,3,'Impulse point');j=vector(impulse_body_n_s,3,'Impulse')
 rr=scaled(d,-released_mass/(retained_mass+released_mass));rd=scaled(d,retained_mass/(retained_mass+released_mass))
 bodies=[]
 for mass,inertia,offset,sign in [(retained_mass,retained_inertia,rr,1),(released_mass,released_inertia,rd,-1)]:
  b=RigidBody(inertia,q,w);arm=plus(point,scaled(offset,-1));angular_impulse=cross(arm,scaled(j,sign))
  b.rate=vector(plus(w,solve(b.factor,angular_impulse)),3,'Released angular rate')
  bodies.append(dict(mass_kg=mass,position_m=plus(p,rotate(q,offset)),velocity_m_s=plus(v,rotate(q,plus(cross(w,offset),scaled(j,sign/mass)))),**b.snapshot()))
 before=rotate(q,mv(combined,w));after=[0.,0.,0.]
 for b,offset,sign in zip(bodies,(rr,rd),(1,-1)):
  # Use exact COM offsets instead of subtracting large absolute coordinates.
  orbital=cross(rotate(q,offset),rotate(q,plus(scaled(cross(w,offset),b['mass_kg']),scaled(j,sign))))
  after=plus(after,plus(b['angular_momentum_inertial_kg_m2_s'],orbital))
 for b in bodies:
  vector(b['position_m'],3,'Separated position');vector(b['velocity_m_s'],3,'Separated velocity')
  vector(b['angular_momentum_inertial_kg_m2_s'],3,'Angular momentum')
  if not math.isfinite(b['rotational_energy_j']):raise ValueError('Non-finite separation energy')
 vector(after,3,'Total angular momentum');vector(before,3,'Initial angular momentum')
 momentum_before=scaled(v,retained_mass+released_mass);momentum_after=plus(scaled(bodies[0]['velocity_m_s'],retained_mass),scaled(bodies[1]['velocity_m_s'],released_mass))
 vector(momentum_before,3,'Initial linear momentum');vector(momentum_after,3,'Final linear momentum')
 return dict(retained=bodies[0],released=bodies[1],assembly_inertia_kg_m2=combined,linear_momentum_before=momentum_before,linear_momentum_after=momentum_after,angular_momentum_about_original_com_before=before,angular_momentum_about_original_com_after=after,external_impulse_n_s=[0.,0.,0.],flight_calibration_verified=False)


def physical_inertia(value,allow_zero=False):
 """Validate a realizable inertia using its positive-semidefinite covariance."""
 if not isinstance(value,(list,tuple)) or len(value)!=3:raise ValueError('Three by three physical inertia required')
 a=[vector(row,3,'Physical inertia row') for row in value]
 scale=max(abs(x) for row in a for x in row)
 if not scale:
  if allow_zero:return a
  raise ValueError('Nonzero physical inertia required')
 if any(abs(a[i][j]-a[j][i])>1e-12*scale for i in range(3) for j in range(3)):raise ValueError('Symmetric physical inertia required')
 # Normalize before principal minors to avoid scale-dependent overflow.
 a=[[x/scale for x in row] for row in a];tr=sum(a[i][i] for i in range(3))/2
 c=[[(tr if i==j else 0)-a[i][j] for j in range(3)] for i in range(3)]
 minors=[c[i][i] for i in range(3)]
 minors += [c[i][i]*c[j][j]-c[i][j]**2 for i in range(3) for j in range(i+1,3)]
 minors += [dot(c[0],cross(c[1],c[2]))]
 if min(minors)<-1e-12:raise ValueError('Inertia loss must describe physical removed material')
 return [[x*scale for x in row] for row in a]
