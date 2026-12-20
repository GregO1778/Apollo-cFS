"""Original FP8 landed engineering qualification with dense physical evidence.

No historical landing or measured hardware calibration is claimed.
"""
from pathlib import Path

def execute(output,bridge=None):
 import copy,json,math
 w=Path(output);w.mkdir(parents=True,exist_ok=True)
 from ags_retained_recovery import RecoverySession
 from ags_acquisition import configuration
 from ags_powered_abort import configuration as vehicle_configuration
 from ags_qualified_initialization import MATRIX_ADDRESSES
 from lunar_environment import LunarEnvironment,MU,RADIUS
 from physical_substeps import advance as physical_advance
 from reference_frames import gimbal_angles
 from cold_physical_recovery import Lm
 from agc_p27 import apply_physical_state
 from agc_state_units import decode_arithmetic
 from ags_ces_contacts import feedback as ces_feedback
 from v47_navigation import assess_transfer
 from v47_orbit_reference import propagate
 from ags_recovery_clock import correction
 from v47_recovery_dialogue import enter,readback
 
 from ags_surface_reference import matrix as moon_matrix,angular_velocity,reference,rotate
 from agc_p27 import apply_block
 from agc_state_units import encode
 cfg=json.loads(configuration());frame=reference()
 for item in cfg['computers'].values():item['reference_matrix']=frame
 qw=math.sqrt(1+sum(frame[i][i] for i in range(3)))/2
 q=[qw,-(frame[2][1]-frame[1][2])/(4*qw),-(frame[0][2]-frame[2][0])/(4*qw),-(frame[1][0]-frame[0][1])/(4*qw)]
 s=RecoverySession(bridge);initial=s.initialize(json.dumps(cfg).encode(),body_to_inertial=q);assert initial['passed'],initial.get('checks');epoch=s.sequence/50
 config=vehicle_configuration(initial,epoch);config['armed']=True;config['main_engine_control']='pgns';config['ags_atca']['mode_control']='attitude_hold'
 omega=rotate(frame,angular_velocity(epoch));mass=config['dry_mass_kg']+config['fuel_kg']+config['rcs']['fuel_kg']+config['attached_stage']['dry_mass_kg']+config['attached_stage']['fuel_kg'];k=100000.
 position=[RADIUS+2-mass*MU/RADIUS**2/(4*k),0,0]
 config.update(position_m=position,velocity_m_s=[0,omega[2]*position[0],-omega[1]*position[0]],body_to_inertial=[1,0,0,0],body_rate_rad_s=omega,surface_rotation_rad_s=omega,initial_state_basis='Landed-start engineering fixture; coherent original state load follows physical attachment',landing_gear=dict(feet_body_m=[[-2.,y,z] for y,z in ((1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.))],stiffness_n_m=k,damping_n_s_m=10000.,friction_coefficient=.5,friction_transition_m_s=.02,maximum_stroke_m=.3,surface_rotation_rad_s=omega,owner='attached_stage',provenance='Explicit stable spring/damper/friction support estimate, 2ms physical step'))
 p=LunarEnvironment(config);s.freefall=False;samples=[];phase='navigation';raw_advance=s.advance
 
 def state(n):
  if bridge:
   packet=bridge.states[n];value=copy.deepcopy(packet['state']);value['cycles']=packet['cycles']
   if n=='LM':
    from original_runtime import decode_dsky
    value['dsky']=decode_dsky(value['relays'])
   return value
  return s.computers[n].status()
 def pulse(address,kind):
  if bridge:bridge.command('LM','pulse',address,kind);return 0
  return s.computers['LM'].lib.cpu_pulse(address,kind)
 def original():return dict(mode=s.memory(0o400),surface=s.memory(0o604),aligned=s.memory(0o606),matrix=[s.memory(a) for a in MATRIX_ADDRESSES],gyro=[s.memory(a) for a in range(0o544,0o547)],accel=[s.memory(a) for a in range(0o540,0o543)])
 import gzip,hashlib
 micro_path=w/'surface-micro.jsonl.gz';micro_file=gzip.open(micro_path,'xt',compresslevel=1);dense=[];micro_count=0
 
 def physical_record():
  return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],stable=p.stable[:],fuel=p.fuel,rcs_fuel=p.rcs.fuel,mass=p.dry+p.attached+p.fuel+p.rcs.fuel,pipa=[m.total for m in p.pipa],asa=[m.total for m in p.asa],gyro=[m.total for m in p.asa_gyro],engine=p.engine,stage_events=copy.deepcopy(p.stage_events))
 physical_start=physical_record()
 def micro_observe(index,before,plant,signal):
  nonlocal micro_count
  micro_file.write(json.dumps(dict(index=micro_count,substep=index,phase=phase,sequence=s.sequence,physical=physical_record(),signal=signal,contact=plant.landing_gear.last,gyro_bias=plant.asa_gyro_cal.bias[:]),separators=(',',':'))+'\n');micro_count+=1
 
 def advance(seconds):
  from procedure_schedule import tick
  for _ in range(tick(seconds)):
   lm=state('LM');ags=state('AGS');signal=physical_advance(p,.02,ags['ports'][16],dict(lm,ags_ports=ags['ports']),parts=10,observe=micro_observe)
   cdu=lm.get('cdu',lm.get('sensors',{}).get('cdu'));angles=ags.get('angle_inputs',ags.get('input_ports',[])[:3]);desired=gimbal_angles(p.attitude,p.stable);q=2*math.pi/32768
   for i,angle in enumerate(desired):
    goal=angle/q;delta=(goal-cdu[i]+16384)%32768-16384;count=max(-64,min(64,math.trunc(delta+math.copysign(1e-9,delta))))
    if lm['channel12']&0o20:count=0
    for _ in range(abs(count)):assert not pulse(0o32+i,0o21 if count>0 else 0o23)
    ai=(1,0,2)[i];ad=((cdu[i]+count)%32768-angles[ai]//4+16384)%32768-16384;ad=max(-64,min(64,ad))
    if ad:s.command('AGS','ags_packet',ai,ad&0o777777)
   for i,count in enumerate(signal['pipa']):
    for _ in range(abs(count)):assert not pulse(0o37+i,0 if count>=0 else 2)
   for channel,count in zip((0o14,0o15,0o16),signal['asa']):s.command('AGS','ags_packet',channel,count&0o777777)
   for channel,count in zip((0o13,0o11,0o12),signal['asa_gyro']):s.command('AGS','ags_packet',channel,count)
   prior=ags['discrete_inputs'] if 'discrete_inputs' in ags else ags['input_ports'][4];value=ces_feedback(prior,lm,signal['engine_on'],p.propulsion_detached,p.ags_atca.mode)
   if value!=prior:s.command('AGS','input',4,value)
   raw_advance(.02)
   dense.append(dict(phase=phase,sequence=s.sequence,cycles={name:state(name)['cycles'] for name in ('LM','AGS')},input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],ports=ags['ports'][:],signal=signal,physical=physical_record(),original=original()))
   if s.sequence%50==0:samples.append(dict(phase=phase,sequence=s.sequence,physical=p.snapshot(),original=original()))
   if p.engine or p.stage_events:raise ValueError('Surface isolation violated')
 s.advance=advance;s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777)
 contacts=state('LM')['channel32']
 for bit in set(j['crew_disable_bit'] for j in p.rcs.jets):contacts &= ~(1<<(bit-1))
 s.command('LM','input',0o32,contacts)
 
 def refresh():
  lm=Lm(s)
  for key in ('RSET','VERB','3','4','ENTER','VERB','3','7','ENTER','0','0','ENTER'):s.key(key)
  words=state('LM')['pgns_initialization']['reference_matrix'];R=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)];load_epoch=epoch+p.elapsed
  inertial_site=[sum(R[j][i]*p.position[j] for j in range(3)) for i in range(3)]
  fixed_site=rotate(moon_matrix(load_epoch),inertial_site)
  site_load=apply_block(lm,0o2020,[w for value in fixed_site for w in encode(value,2**27)])
  load_epoch=epoch+p.elapsed
  y=[sum(R[j][i]*v[j] for j in range(3)) for v in (p.position,p.velocity) for i in range(3)];load=apply_physical_state(lm,'LM',y[:3],y[3:],load_epoch)
  cfg=initial['configuration']['computers']['LM']['states']['CSM'];csm=cfg['position_m']+cfg['velocity_m_s'];remaining=load_epoch
  while remaining>0:dt=min(remaining,1000.);csm=propagate(csm,dt);remaining-=dt
  companion=apply_physical_state(lm,'CSM',csm[:3],csm[3:],load_epoch);s.advance(2)
  print('before P68',state('LM')['dsky'],flush=True)
  for key in ('VERB','3','7','ENTER','6','8','ENTER'):
   s.key(key);print('P68 key',key,state('LM')['dsky'],flush=True)
  s.key('KEY REL')
  for _ in range(500):
   if _%50==49:s.key('KEY REL')
   d=state('LM')['dsky']
   if d['verb']=='06' and d['noun']=='43':break
   s.advance(.02)
  else:
   (w/'surface-navigation-v12-debug.json').write_text(json.dumps(dict(lm=state('LM'),physical=p.snapshot(),erasable=[Lm(s).command(dict(command='memory',bank=a//256,address=a%256))['value'] for a in range(2048)])))
   raise ValueError('Original P68 did not request landing confirmation: '+repr(d))
  surface_flag=Lm(s).command(dict(command='memory',address=0o104))['value']
  print('P68',d,'flag8',surface_flag,flush=True)
  assert surface_flag&128,'Original P68 surface flag missing'
  s.command('LM','input',0o32,state('LM')['channel32']&~(1<<12));s.advance(.2);s.command('LM','input',0o32,state('LM')['channel32']|(1<<12));s.advance(2)
  print('after P68',state('LM')['dsky'],flush=True)
  s.begin_navigation_observation()
  for contact in (0o757777,0o777777):s.command('AGS','input',5,contact);s.advance(1.1)
  s.command('AGS','deda_buffer',0o414,10000);s.advance(3)
  def clock():return dict(physical_seconds=p.elapsed,sequence=s.sequence,words=[s.memory(0o377),s.memory(0o353)])
  observations=[];previous=clock()
  for _ in range(220):
   s.advance(.02);current=clock()
   if current['words'][0]!=previous['words'][0]:
    observations.append(dict(current,prior=previous))
    if len(observations)==2:break
   previous=current
  plan=correction(observations,0.,epoch,allow_hours=True);prompt=enter(s,lambda:lm.command(dict(command='state'))['dsky'])
  for key in plan['keys']:s.key({'V':'VERB','E':'ENTER'}.get(key,key))
  display=readback(s,lambda:lm.command(dict(command='state'))['dsky'],plan['registers']);s.command('LM','input',0o32,0o57777);s.advance(.2);s.command('LM','input',0o32,contacts)
  for _ in range(3000):
   dsky=lm.command(dict(command='state'))['dsky']
   if dsky['verb']=='50' and dsky['noun']=='16':
    transfer=assess_transfer(dict(passed=True,receiver_history=s.history))
    if transfer['passed'] and transfer['data_consumed']:break
   s.advance(.02)
  else:raise ValueError('Surface V47 transfer incomplete')
  s.key('ENTER');alignment=s.align_after_reset();s.advance(2)
  return dict(load=load,companion=companion,clock=plan,observations=observations,prompt=prompt,display=display,transfer=transfer,alignment=alignment,physical=p.snapshot(),original=original())
 
 try:
  navigation=refresh();print('navigation',navigation['transfer']['passed'],p.elapsed,original(),flush=True)
  phase='store-azimuth'
  for contact in (0o757777,0o777777):s.command('AGS','input',5,contact);s.advance(1.1)
  s.command('AGS','deda_buffer',0o413,10000);s.advance(3);assert original()['surface']&0o400000
  phase='lunar-alignment';s.mode(40000,65536);s.advance(300);print('lunar alignment',p.elapsed,original(),flush=True)
  phase='surface-gyro';p.asa_gyro_cal.bias[:]=[1e-5,-1.5e-5,2e-5];s.mode(60000,98304);s.advance(310);print('surface gyro',p.elapsed,original(),flush=True)
  phase='surface-accelerometer';s.mode(70000,114688);s.advance(310);print('surface accelerometer',p.elapsed,original(),flush=True)
  micro_file.close()
  content_digest=hashlib.sha256()
  with gzip.open(micro_path,'rb') as source:
   for chunk in iter(lambda:source.read(1048576),b''):content_digest.update(chunk)
  result=dict(micro_content_sha256=content_digest.hexdigest(),qualified=False,initial=initial,configuration=config,frame=frame,optical_body_to_inertial=q,navigation=navigation,samples=samples,physical=p.snapshot(),physical_start=physical_start,dense=dense,microsteps=micro_count,micro_sha256=hashlib.sha256(micro_path.read_bytes()).hexdigest(),original=original())
  (w/'surface.json').write_text(json.dumps(result))
  return result
 finally:micro_file.close();s.advance=raw_advance
