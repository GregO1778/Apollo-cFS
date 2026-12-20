"""Monopole plus supplied unnormalized J2/J3/J4 and consistent tidal tensor.

The fixed inertial symmetry axis and coefficients are caller data, not an
Apollo gravity solution. Potential is negative gravitational potential per kg.
"""
import copy
import math
from reference_frames import vector,rotate,inverse
from rigid_body import cross,mv,tensor

class GravityField:
 def __init__(self,mu,radius,config=None):
  if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in (mu,radius)):raise ValueError('Positive finite gravity constants required')
  self.mu=mu;self.radius=radius;self.config=copy.deepcopy(config)
  self.j2=0.;self.j3=0.;self.j4=0.;self.axis=[0.,0.,1.];self.reference_radius=radius;self.torques=False
  if config is not None:
   keys={'j2','reference_radius_m','axis_inertial','gravity_gradient_torque','provenance'}
   if not isinstance(config,dict) or keys-set(config) or set(config)-keys-{'j3','j4'}:raise ValueError('Complete explicit gravity definition required')
   if type(config['j2']) not in (int,float) or not math.isfinite(config['j2']) or abs(config['j2'])>.1:raise ValueError('J2 outside supported envelope')
   if type(config['reference_radius_m']) not in (int,float) or not math.isfinite(config['reference_radius_m']) or not 0<config['reference_radius_m']<=2*radius:raise ValueError('Invalid gravity reference radius')
   if type(config['gravity_gradient_torque']) is not bool:raise ValueError('Explicit gravity torque selection required')
   if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Gravity coefficient provenance required')
   self.axis=vector(config['axis_inertial'],3,'Gravity symmetry axis')
   if abs(math.hypot(*self.axis)-1)>1e-12:raise ValueError('Unit gravity symmetry axis required')
   self.j2=config['j2'];self.reference_radius=config['reference_radius_m'];self.torques=config['gravity_gradient_torque']
   for name in ('j3','j4'):
    value=config.get(name,0.)
    if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>.1:raise ValueError('Invalid '+name+' gravity coefficient')
    setattr(self,name,value)
 @staticmethod
 def _legendre(n,s):
  # Polynomial and its first two derivatives, no pole singularity.
  if n==3:return ((5*s**3-3*s)/2,(15*s*s-3)/2,15*s)
  return ((35*s**4-30*s*s+3)/8,(140*s**3-60*s)/8,(420*s*s-60)/8)
 def _point(self,position):
  p=vector(position,3,'Gravity position');r=math.sqrt(sum(x*x for x in p))
  if not math.isfinite(r) or r<=0:raise ValueError('Nonzero finite gravity radius required')
  return p,r,sum(a*b for a,b in zip(p,self.axis))
 def potential(self,position):
  p,r,z=self._point(position)
  value=-self.mu/r+self.mu*self.j2*self.reference_radius**2/(2*r**3)*(3*z*z/r**2-1)
  for n,j in ((3,self.j3),(4,self.j4)):
   if j:value+=self.mu/r*j*(self.reference_radius/r)**n*self._legendre(n,z/r)[0]
  return value
 def acceleration(self,position):
  p,r,z=self._point(position);a=[-self.mu*x/r**3 for x in p]
  if self.j2:
   factor=1.5*self.mu*self.j2*self.reference_radius**2/r**5;h=5*z*z/r**2-1
   a=[a[i]+factor*(h*p[i]-2*z*self.axis[i]) for i in range(3)]
  for n,j in ((3,self.j3),(4,self.j4)):
   if j:
    s=z/r;leg,first,_=self._legendre(n,s);factor=self.mu/r**2*j*(self.reference_radius/r)**n
    a=[a[i]+factor*(((n+1)*leg+s*first)*p[i]/r-first*self.axis[i]) for i in range(3)]
  return vector(a,3,'Gravity acceleration')
 def gradient(self,position):
  p,r,z=self._point(position);s=r*r;k=self.axis
  result=[[-self.mu/r**3*((1 if i==j else 0)-3*p[i]*p[j]/s) for j in range(3)] for i in range(3)]
  if self.j2:
   factor=1.5*self.mu*self.j2*self.reference_radius**2/r**5;h=5*z*z/s-1
   derivative=[10*z*k[j]/s-10*z*z*p[j]/s**2 for j in range(3)]
   for i in range(3):
    for j in range(3):result[i][j]+=factor*(h*(1 if i==j else 0)+p[i]*derivative[j]-2*k[i]*k[j]-5*(h*p[i]-2*z*k[i])*p[j]/s)
  for degree,coefficient in ((3,self.j3),(4,self.j4)):
   if coefficient:
    u=[x/r for x in p];latitude=z/r
    leg,first,second=self._legendre(degree,latitude)
    f=(degree+1)*leg+latitude*first;df=(degree+2)*first+latitude*second
    factor=self.mu/r**3*coefficient*(self.reference_radius/r)**degree
    for i in range(3):
     for j in range(3):
      result[i][j]+=factor*(-(degree+2)*u[j]*(f*u[i]-first*k[i])+f*(int(i==j)-u[i]*u[j])+(df*u[i]-second*k[i])*(k[j]-latitude*u[j]))
  return [vector(row,3,'Gravity gradient') for row in result]
 def torque(self,position,attitude,inertia):
  if not self.torques:return [0.,0.,0.]
  inertia,_=tensor(inertia);gradient=self.gradient(position)
  # Q is the second mass moment, Q = trace(I)/2 * identity - I.
  tr=sum(inertia[i][i] for i in range(3))/2;torque=[0.,0.,0.]
  for j in range(3):
   axis=[float(i==j) for i in range(3)]
   column=rotate(inverse(attitude),mv(gradient,rotate(attitude,axis)))
   moment=[(tr if i==j else 0)-inertia[i][j] for i in range(3)]
   torque=[a+b for a,b in zip(torque,cross(moment,column))]
  return vector(torque,3,'Gravity torque')
 def snapshot(self):
  result=dict(model='monopole plus supplied J2' if self.config is not None else 'monopole',mu_m3_s2=self.mu,reference_radius_m=self.reference_radius,j2=self.j2,axis_inertial=self.axis[:],gravity_gradient_torque=self.torques,configuration=copy.deepcopy(self.config),flight_calibration_verified=False)
  if self.j3 or self.j4:result.update(model='monopole plus supplied J2/J3/J4',j3=self.j3,j4=self.j4)
  return result
