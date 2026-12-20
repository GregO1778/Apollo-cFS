"""Independent continuous calibration-to-navigation/control evidence audit."""
import math
from fractions import Fraction
from ags_calibration_evidence import assess as calibration_assess
from ags_acquisition_evidence import rk4,rotate
from cold_navigation_reference import transform
from guidance_sensor_recovery import qualified

def assess(f):
 failures=[]
 def need(ok,msg):
  if not ok and msg not in failures:failures.append(msg)
 try:
  failures.extend(calibration_assess(f)['failures']);flight=f['flight_continuation'];c=flight['control_handoff'];prior=c['before'];seq=c['sequence_before'];jets=c['jets'];counts={}
  for k in ('seconds','position','velocity','attitude','rate','mass','fuel','rcs_fuel','stage_events'):need(prior[k]==flight['calibration']['after'][k],'Handoff replaced calibration endpoint')
  need(seq==flight['calibration']['sequence_after'],'Handoff reset scheduler')
  from v47_navigation import assess_transfer
  transfer=assess_transfer(dict(passed=True,receiver_history=flight['navigation_refresh']['receiver_history']))
  need(transfer['passed'] and transfer['data_consumed'] and transfer==flight['navigation_refresh']['transfer'] and transfer==flight['navigation_refresh']['proof']['transfer'],'Fresh handoff transfer evidence differs')
  need(transfer['complete_at']>c['sequence_before']/50,'Handoff reused pre-calibration transfer')

  def nav(proof,state):
   epoch=f['attachment_epoch']+state['seconds'];delta=proof['navigation_epoch']+proof['ags_k_seconds']-epoch;age=epoch-proof['load_epoch']
   need(abs(proof['seconds']-state['seconds'])<1e-8 and 0<=age<=300 and abs(delta)<=2.1,'Stale handoff navigation')
   if not math.isfinite(delta) or abs(delta)>2.1:return
   y=state['position']+state['velocity'];n=max(1,math.ceil(abs(delta)/.01));dt=delta/n
   def d(y,t):
    radius=math.hypot(*y[:3]);return y[3:]+[-4.9028e12*x/radius**3 for x in y[:3]]
   for _ in range(n):y=rk4(y,dt,d)
   y=transform(f['cold_alignment'],y);bounds=[512*.3048+.001*age**2]*3+[.5*.3048+.002*age]*3
   need(len(proof['navigation_state'])==6 and all(abs(a-b)<=bound for a,b,bound in zip(proof['navigation_state'],y,bounds)),'Handoff navigation differs from physical trajectory')
   need(qualified(proof['sensor_delivery'],state['seconds']) and proof['ags_mode']==0,'Handoff sensors/mode unqualified')
   need(proof['transfer']['passed'] and proof['transfer']['data_consumed'],'Handoff transfer not consumed')
  refreshed=False
  for row in c['rows']:
   a=row['before'];b=row['after'];phase=row['phase'];dt=b['seconds']-a['seconds'];counts[phase]=counts.get(phase,0)+1
   physical=lambda x:{k:v for k,v in x.items() if k!='atca'}
   need(physical(a)==physical(prior) and row['sequence']==seq+1 and abs(dt-.02)<1e-8,'Disconnected handoff step')
   need(phase in ('navigation-refresh','centered','original-hold','handback'),'Unknown handoff phase')
   if phase=='centered' and not refreshed:
    nav(flight['navigation_refresh']['proof'],a);refreshed=True
   selected=bool(row['input30']&0o1000)
   need(selected==(phase in ('centered','original-hold')) and row['input31']==(0o77777 if phase=='original-hold' else 0o37777),'Handoff authority/crew contacts differ')
   need(row['input30']&4 and not b['engine'] and b['fuel']==c['before']['fuel'],'Handoff propulsion not disarmed')
   need(a['stage_events']==b['stage_events']==c['before']['stage_events'],'Handoff restaged vehicle')
   for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
    gap=Fraction(row['original_cycles'][name])-Fraction(seq,50)*hz;need(0<=gap<=slack,'Handoff original clock mismatch')
   if phase!='navigation-refresh':need(row['mode']==0,'Original inertial mode lost')
   need(row['bias_words']==flight['calibration']['original_after']['bias_words'],'Calibration compensation lost during handoff')
   if selected:
    error=[(-(x&0o377777) if x&0o400000 else x)*.26179938/131072 for x in row['ports'][8:11]]
    need(math.dist(error,b['atca']['error_rad'])<1e-12,'Handoff errors disconnected from original outputs')
    demands=[-r if phase=='centered' else .25*e-r for e,r in zip(error,a['rate'])]
    need(math.dist(demands,b['atca']['rate_demands_rad_s'])<1e-12,'Handoff physical rate feedback differs')
    cfg=b['atca']['configuration'];need(cfg['powered'] and not cfg['failed'] and cfg['mode_control']=='attitude_hold' and cfg.get('mode_fault','none')=='none' and not cfg.get('output_faults'),'Handoff hardware fault bypassed')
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
   prior=b;seq=row['sequence']
  need(counts.get('centered')==100 and counts.get('original-hold')==1500 and counts.get('handback')==100 and counts.get('navigation-refresh',0)>0,'Incomplete handoff phases')
  need(prior==c['after'] and seq==c['sequence_after'],'Handoff endpoint mismatch')
  nav(c['proof'],c['after'])
 except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError) as exc:failures.append(str(exc))
 return dict(passed=not failures,failures=failures)
