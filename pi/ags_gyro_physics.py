"""Independent jet ledger and RK4 dynamics for gyro qualification steps."""
import math
from ags_acquisition_evidence import rk4,rotate

def check(a,b,row,jets,need):
 dt=b['seconds']-a['seconds'];selected=bool(row['input30']&0o1000)
 command=b['atca']['jet_words'] if selected else [row['channel5'],row['channel6']]
 force=[0.,0.,0.];torque=[0.,0.,0.];burn=0.
 for i,j in enumerate(jets):
  need(j['time_constant_s']==0 and j['secondary_force_body_n']==[0,0,0] and j['secondary_torque_body_nm']==[0,0,0],'Unsupported jet model')
  active=bool(command[j['channel']-5]&(1<<(j['bit']-1))) and bool(row['input32']&(1<<(j['crew_disable_bit']-1)))
  impulse=b['jet_impulses'][i]-a['jet_impulses'][i];need(abs(impulse-(j['thrust_n']*dt if active else 0))<1e-7 and b['jet_levels'][i]==float(active),'Jet impulse disconnected from contact')
  v=[(j['thrust_n'] if active else 0)*x for x in j['direction_body']];x,y,z=j['location_body_m'];fx,fy,fz=v
  force=[u+v for u,v in zip(force,v)];torque=[u+v for u,v in zip(torque,[y*fz-z*fy,z*fx-x*fz,x*fy-y*fx])];burn+=impulse/(j['isp_s']*9.80665)
 need(math.dist(force,b['force'])<1e-7 and math.dist(torque,b['torque'])<1e-7,'Force or torque ledger mismatch')
 need(abs(a['rcs_fuel']-b['rcs_fuel']-burn)<1e-8 and b['rcs_fuel']>=0,'RCS fuel ledger mismatch')
 need(abs((a['mass']-b['mass'])-burn)<1e-8,'Mass ledger mismatch')
 for state in (a,b):need(all(abs(state['inertia'][i][j]-(state['mass'] if i==j else 0))<1e-7 for i in range(3) for j in range(3)),'Changed spherical fixture inertia')
 def rotation(y,t):
  w,x,yq,z,wx,wy,wz=y;mass=a['mass']+(b['mass']-a['mass'])*t
  return [-(x*wx+yq*wy+z*wz)/2,(w*wx+yq*wz-z*wy)/2,(w*wy+z*wx-x*wz)/2,(w*wz+x*wy-yq*wx)/2,*[v/mass for v in torque]]
 start=a['attitude']+a['rate'];end=rk4(start,dt,rotation);norm=math.hypot(*end[:4]);end[:4]=[v/norm for v in end[:4]]
 need(math.dist(end,b['attitude']+b['rate'])<1e-9,'Independent rotation differs')
 half=rk4(start,dt/2,lambda y,t:rotation(y,t/2));norm=math.hypot(*half[:4]);mid=[v/norm for v in half[:4]];specific=rotate(mid,[v/((a['mass']+b['mass'])/2) for v in force])
 def dynamics(y,t):
  radius=math.hypot(*y[:3]);return y[3:]+[-4.9028e12*x/radius**3+v for x,v in zip(y[:3],specific)]
 y=rk4(a['position']+a['velocity'],dt,dynamics);need(math.dist(y[:3],b['position'])<.001 and math.dist(y[3:],b['velocity'])<.00001,'Independent translation differs')
 need(max(map(abs,b['rate']))<.02,'Handoff rates exceed existing envelope')
