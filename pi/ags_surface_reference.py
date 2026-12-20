"""Unqualified independent transcription of Luminary MOONMX geometry."""
import math

def matrix(seconds):
 # CONTROLLED_CONSTANTS.agc and PLANETARY_INERTIAL_ORIENTATION.agc.
 # Synthetic TEPHEM=0; no historical epoch claim.
 B=2*math.pi*(.06511941688-1.145529390e-16*seconds*100)
 N=2*math.pi*(.8788308600-1.703706128e-11*seconds*100)
 F=2*math.pi*(.6552737750+4.253263471e-9*seconds*100)
 si=.02676579050;ci=.9996417320
 A=[math.cos(N),math.cos(B)*math.sin(N),math.sin(B)*math.sin(N)]
 V=[-math.sin(N),math.cos(B)*math.cos(N),math.sin(B)*math.cos(N)]
 C=[0,-math.sin(B),math.cos(B)]
 D=[v*ci-c*si for v,c in zip(V,C)]
 return [[-a*math.cos(F)-d*math.sin(F) for a,d in zip(A,D)],[a*math.sin(F)-d*math.cos(F) for a,d in zip(A,D)],[v*si+c*ci for v,c in zip(V,C)]]

def angular_velocity(seconds):
 a=matrix(seconds-.5);b=matrix(seconds+.5);m=matrix(seconds)
 # R=M.T, angular skew = Rdot R.T = Mdot.T M.
 w=[[sum((b[k][i]-a[k][i])*m[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
 return [(w[2][1]-w[1][2])/2,(w[0][2]-w[2][0])/2,(w[1][0]-w[0][1])/2]

def reference():
 a=angular_velocity(0);b=[-7,114,-7];a=[v/math.hypot(*a) for v in a];b=[v/math.hypot(*b) for v in b]
 v=[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];c=sum(x*y for x,y in zip(a,b))
 K=[[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]]
 return [[int(i==j)+K[i][j]+sum(K[i][k]*K[k][j] for k in range(3))/(1+c) for j in range(3)] for i in range(3)]

def rotate(m,v):return [sum(a*b for a,b in zip(row,v)) for row in m]