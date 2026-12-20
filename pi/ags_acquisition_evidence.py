"""Independent stepwise acquisition geometry, force, rotation and contact audit."""
import copy,math
from fractions import Fraction
from cold_powered_evidence import assess as powered_assess
from agc_state_units import decode_arithmetic
from v47_orbit_reference import propagate

def rotate(q,v):
 w,x,y,z=q;a,b,c=v
 return [(1-2*(y*y+z*z))*a+2*(x*y-w*z)*b+2*(x*z+w*y)*c,2*(x*y+w*z)*a+(1-2*(x*x+z*z))*b+2*(y*z-w*x)*c,2*(x*z-w*y)*a+2*(y*z+w*x)*b+(1-2*(x*x+y*y))*c]

def rk4(y,dt,fn):
 a=fn(y,0);b=fn([x+dt*k/2 for x,k in zip(y,a)],.5);c=fn([x+dt*k/2 for x,k in zip(y,b)],.5);d=fn([x+dt*k for x,k in zip(y,c)],1)
 return [x+dt*(i+2*j+2*k+l)/6 for x,i,j,k,l in zip(y,a,b,c,d)]

def assess(f):
 failures=[]
 def need(ok,msg):
  if not ok and msg not in failures:failures.append(msg)
 try:
  allc=f['flight_continuation'];prefix=dict(f);prefix['flight_continuation']=allc['powered'];failures.extend(powered_assess(prefix)['failures']);c=allc['acquisition'];selection=c.get('selection','companion');need(selection in ('companion','thrust'),'Unknown acquisition selection');rows=c['rows'];prior=c['before'];seq=c['sequence_before'];jets=c['jets'];counts={};settled=0;angle=None
  for k in ('seconds','position','velocity','attitude','rate','fuel','rcs_fuel','mass','stage_events'):need(prior[k]==allc['powered']['after'][k],'Acquisition replaced powered endpoint')
  need(seq==allc['powered']['sequence_after'] and c['attachment_epoch']==f['attachment_epoch'],'Acquisition clock origin changed')
  configuration=f['initialization']['configuration']['computers']['LM']['states']['CSM'];orbit=propagate(configuration['position_m']+configuration['velocity_m_s'],f['attachment_epoch']+prior['seconds'])
  words=f['initialization']['initialization']['final_computers']['LM']['state']['pgns_initialization']['reference_matrix'];matrix=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
  physical=lambda x:{k:v for k,v in x.items() if k!='atca'}
  for row in rows:
   a=row['before'];b=row['after'];phase=row['phase'];dt=b['seconds']-a['seconds'];counts[phase]=counts.get(phase,0)+1
   need(phase in ('prepare','acquisition','handback'),'Unknown acquisition phase')
   need(physical(a)==physical(prior) and row['sequence']==seq+1 and abs(dt-.02)<1e-8,'Disconnected step sequence')
   need(a['stage_events']==b['stage_events']==c['before']['stage_events'],'Acquisition restaged vehicle')
   for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
    gap=Fraction(row['original_cycles'][name])-Fraction(seq,50)*hz;need(0<=gap<=slack,'Original execution clock mismatch')
   need(row['input30']&4 and not b['engine'] and b['fuel']==c['before']['fuel'],'Acquisition propulsion not disarmed')
   selected=bool(row['input30']&0o1000)
   need(selected==(phase=='acquisition') and row['input31']==(0o77777 if selected else 0o37777),'Authority or crew contact mismatch')
   if phase!='prepare':need(row['mode']==32768 and row['selector']==(16384 if selection=='thrust' else 0),'Original acquisition selector changed')
   if selected:
    error=[(-(x&0o377777) if x&0o400000 else x)*.26179938/131072 for x in row['ports'][8:11]]
    need(max(abs(x-y) for x,y in zip(error,b['atca']['error_rad']))<1e-12,'ATCA errors disconnected from original outputs')
    need(max(abs(.25*e-r-d) for e,r,d in zip(error,a['rate'],b['atca']['rate_demands_rad_s']))<1e-12,'ATCA rate feedback mismatch')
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
   orbit=propagate(orbit,.02,.02);target=[sum(matrix[i][j]*orbit[j] for j in range(3)) for i in range(3)];need(math.dist(target,b['csm'])<1e-6,'Companion propagation differs')
   delta=[x-y for x,y in zip(target,b['position'])];distance=math.hypot(*delta);need(0<distance<((1<<17)-1)*32*.3048,'Original range overflow')
   z=rotate(b['attitude'],[0,0,1])
   if selection=='thrust':
    from v47_cfs_acceptance import signed18
    w=c['reference_words'];need(w==f['proof']['cold_navigation']['alignment']['reference_words'],'Changed recovered pointing frame')
    new=[[decode_arithmetic(w[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
    cof=[[matrix[(i+1)%3][(j+1)%3]*matrix[(i+2)%3][(j+2)%3]-matrix[(i+1)%3][(j+2)%3]*matrix[(i+2)%3][(j+1)%3] for j in range(3)] for i in range(3)]
    det=sum(matrix[0][j]*cof[0][j] for j in range(3));inertial=[sum(cof[j][i]*z[j]/det for j in range(3)) for i in range(3)];z=[sum(new[i][j]*inertial[j] for j in range(3)) for i in range(3)]
    need(len(b['desired'])==3 and all(type(v) is int and 0<=v<=0o777777 for v in b['desired']),'Invalid original pointing words')
    delta=[signed18(v)/65536 for v in b['desired']];distance=math.hypot(*delta);need(abs(distance-1)<.001,'Invalid original thrust direction')
   angle=math.degrees(math.acos(max(-1,min(1,sum(x*y/distance for x,y in zip(z,delta))/math.hypot(*z)))))
   if phase=='acquisition' and counts[phase]==4500:need(abs(angle-c['pointing_deg'])<1e-7,'Reported pointing differs')
   if phase=='acquisition' and counts[phase]>3000:
    need(angle<2 and max(map(abs,b['rate']))<.02,'Acquisition not continuously settled');settled+=1
   if phase=='handback':need(b['rcs_fuel']==a['rcs_fuel'] and max(map(abs,b['rate']))<.02,'Unsafe handback')
   prior=b;seq=row['sequence']
  need(counts==dict(prepare=520 if selection=='thrust' else 260,acquisition=4500,handback=100) and settled==1500,'Incomplete acquisition exposure')
  need(prior==c['after'] and seq==c['sequence_after'],'Endpoint disconnected')
  for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   gap=Fraction(c['original_cycles_after'][name])-Fraction(seq,50)*hz;need(0<=gap<=slack,'Original final clock mismatch')
  need(c['acquired']==rows[-101]['after'],'Acquired boundary disconnected')
 except (KeyError,TypeError,ValueError,IndexError,ZeroDivisionError,OverflowError) as exc:failures.append(str(exc))
 return dict(passed=not failures,failures=failures,physical_steps=len(rows) if 'rows' in locals() else 0,settled_steps=settled if 'settled' in locals() else 0,historical_validation=False)
