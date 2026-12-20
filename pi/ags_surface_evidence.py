"""Independent streaming contact/dynamics/pulse review of the surface investigation."""
from pathlib import Path
import gzip,json,math,sys,hashlib
from ags_acquisition_evidence import rk4,rotate
def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def inv(q):return [q[0],-q[1],-q[2],-q[3]]
def physical_step(a,row,config,totals,metrics,count,need):
 gear=config['landing_gear']
 need(len(row['contact']['contacts'])==4,'Four-foot contact record incomplete')
 b=row['physical'];dt=b['seconds']-a['seconds'];need(row['index']==count and row['substep']==count%10 and abs(dt-.002)<1e-8,'Microstep clock/index discontinuity')
 force=[0.,0.,0.];torque=[0.,0.,0.]
 for foot,actual in zip(gear['feet_body_m'],row['contact']['contacts']):
  point=[x+y for x,y in zip(a['position'],rotate(a['attitude'],foot))];radius=math.hypot(*point);normal=[v/radius for v in point];penetration=max(0.,1737400-radius)
  spin=rotate(a['attitude'],cross(a['rate'],foot));ground=cross(gear['surface_rotation_rad_s'],point);relative=[a['velocity'][i]+spin[i]-ground[i] for i in range(3)];vn=sum(x*y for x,y in zip(relative,normal));load=max(0.,gear['stiffness_n_m']*penetration-gear['damping_n_s_m']*vn) if penetration else 0.
  tangent=[v-vn*n for v,n in zip(relative,normal)];drag=gear['friction_coefficient']*load/max(gear['friction_transition_m_s'],math.hypot(*tangent));body=rotate(inv(a['attitude']),[load*n-drag*v for n,v in zip(normal,tangent)]);moment=cross(foot,body)
  force=[x+y for x,y in zip(force,body)];torque=[x+y for x,y in zip(torque,moment)]
  need(0<load and 0<penetration<gear['maximum_stroke_m'],'Surface support lost or stroke exceeded');need(abs(load-actual['normal_force_n'])<.001,'Contact normal load differs')
 fe=math.dist(force,row['contact']['force_body_n']);metrics['max_contact_force_error']=max(metrics['max_contact_force_error'],fe);need(fe<.001 and math.dist(torque,row['contact']['torque_body_nm'])<.001,'Contact wrench differs')
 mass=a['mass'];need(all(abs(config['rigid_body']['inertia_kg_m2'][i][j]-(mass if i==j else 0))<1e-7 for i in range(3) for j in range(3)),'Spherical inertia changed')
 def rotation(y,t):
  w,x,yq,z,wx,wy,wz=y
  return [-(x*wx+yq*wy+z*wz)/2,(w*wx+yq*wz-z*wy)/2,(w*wy+z*wx-x*wz)/2,(w*wz+x*wy-yq*wx)/2,*[v/mass for v in torque]]
 start=a['attitude']+a['rate'];end=rk4(start,dt,rotation);half=rk4(start,dt/2,rotation)
 end[:4]=[v/math.hypot(*end[:4]) for v in end[:4]];half[:4]=[v/math.hypot(*half[:4]) for v in half[:4]]
 re=math.dist(end,b['attitude']+b['rate']);metrics['max_rotation_error']=max(metrics['max_rotation_error'],re);need(re<1e-9,'Independent rotation differs')
 body=[v/mass for v in force];specific=rotate(half[:4],body)
 def derivative(y,t):
  radius=math.hypot(*y[:3]);return y[3:]+[-4.9028e12*x/radius**3+v for x,v in zip(y[:3],specific)]
 predicted=rk4(a['position']+a['velocity'],dt,derivative);pe=math.dist(predicted[:3],b['position']);ve=math.dist(predicted[3:],b['velocity']);metrics['max_position_error']=max(metrics['max_position_error'],pe);metrics['max_velocity_error']=max(metrics['max_velocity_error'],ve);need(pe<.001 and ve<.00001,'Independent supported translation differs')
 rates=dict(pipa=[v/.01 for v in rotate(inv(a['stable']),specific)],asa=[32000+v/(.003125*.3048) for v in body],gyro=[32000+(v+e)*65536 for v,e in zip(half[4:],row['gyro_bias'])])
 for key in totals:
  totals[key]=[x+dt*y for x,y in zip(totals[key],rates[key])];error=max(abs(x-y) for x,y in zip(totals[key],b[key]));metrics['max_pulse_error']=max(metrics['max_pulse_error'],error);need(error<1.001,'Independent sensor pulse integral differs');need(row['signal'][{'gyro':'asa_gyro'}.get(key,key)]==[y-x for x,y in zip(a[key],b[key])],'Sensor pulse ledger differs')
 need(not b['engine'] and not b['stage_events'] and all(a[k]==b[k] for k in ('mass','fuel','rcs_fuel')),'Surface authority/inventory changed')
 return b

def review(f,path):
 failures=[];metrics=dict(max_contact_force_error=0.,max_position_error=0.,max_velocity_error=0.,max_rotation_error=0.,max_pulse_error=0.);count=0
 def need(ok,msg):
  if not ok and msg not in failures:failures.append(msg)
 config=f['configuration'];gear=config['landing_gear'];a=f['physical_start'];origin=f['initial']['elapsed_seconds'];totals={key:list(map(float,a[key])) for key in ('pipa','asa','gyro')};phase_modes=[];previous_mode=None
 need(hashlib.sha256(path.read_bytes()).hexdigest()==f['micro_sha256'],'Microstep archive changed')
 need(config.get('pipa_calibration',{})=={} and config.get('asa_calibration',{})=={} and not any(config.get('instrument_locations',{}).values()),'Unsupported instrument calibration/offset')
 with gzip.open(path,'rt') as stream:
  for line in stream:
   row=json.loads(line);b=physical_step(a,row,config,totals,metrics,count,need)
   if count%10==9:
    macro=f['dense'][count//10];need(macro['physical']==b and macro['sequence']==row['sequence']+1,'Micro/macro endpoint differs');need(abs(macro['sequence']/50-origin-b['seconds'])<1e-6,'Computer/physical clock mismatch')
    mode=macro['original']['mode']
    if mode!=previous_mode:phase_modes.append(mode);previous_mode=mode
   a=b;count+=1
 need(count==f['microsteps']==len(f['dense'])*10,'Incomplete dense capture')
 need(phase_modes==[0,49152,0,65536,98304,0,114688,0],'Original mode sequence differs')
 residual,navigation=flight_evidence(f,need)
 return dict(passed=not failures,failures=failures,metrics=metrics,microsteps=count,modes=phase_modes,gyro_residual_rad_s=residual,navigation=navigation,qualified=False)


def flight_evidence(f,need):
 origin=f["initial"]["elapsed_seconds"]
 def signed(v):return v-262144 if v&131072 else v
 residual=[bias+signed(word)/(2**30*.02) for bias,word in zip([1e-5,-1.5e-5,2e-5],f['original']['gyro'])];need(max(map(abs,residual))<2e-6,'Surface gyro residual exceeds unchanged gate');need(f['original']['accel']==[0,0,0],'Surface acceleration incorrectly canceled')
 from v47_cfs_acceptance import format_expected
 n=f['navigation'];words=n['transfer']['received'];physical_epoch=format_expected(words)['epoch_seconds']+n['clock']['seconds']-origin
 pair=next(((a['physical'],b['physical']) for a,b in zip(f['dense'],f['dense'][1:]) if a['physical']['seconds']<=physical_epoch<=b['physical']['seconds']),None)
 need(pair is not None,'Transferred epoch outside dense physical capture');navigation=None
 if pair:
  left,right=pair;fraction=(physical_epoch-left['seconds'])/(right['seconds']-left['seconds']);expected=[a+fraction*(b-a) for key in ('position','velocity') for a,b in zip(left[key],right[key])];actual=[signed(w)*64*.3048 for w in words[:3]]+[signed(w)/16*.3048 for w in words[4:7]];errors=[a-b for a,b in zip(actual,expected)];bounds=[512*.3048]*3+[.5*.3048]*3
  navigation=dict(errors=errors,bounds=bounds,physical_epoch=physical_epoch);need(all(abs(e)<=b for e,b in zip(errors,bounds)),'Surface navigation exceeds unchanged word-resolution gate')
 need(f['initial']['passed'] and n['transfer']['passed'] and n['transfer']['data_consumed'],'Original initialization/receipt incomplete')
 lunar=[row for row in f['dense'] if row['phase']=='lunar-alignment' and row['original']['mode']==65536]
 need(bool(lunar) and bool(lunar[-1]['original']['aligned']&131072),'Original lunar alignment did not complete')
 need(all(abs(signed(word)/65536-(1 if i in (0,4,8) else 0))<.001 for i,word in enumerate(lunar[-1]['original']['matrix'])) if lunar else False,'Lunar alignment disagrees with physical surface attitude')
 return residual,navigation
