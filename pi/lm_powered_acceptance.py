"""Original Luminary powered-flight acceptance on a source-nominal LM plant.

These are synthetic initial states, not Apollo 17 historical reproductions.
P51, P27 and crew controls initialize the unchanged original flight image.
The vehicle supplies measured inertial/radar inputs and integrates timed outputs.
"""
import argparse,json,math,hashlib
from pathlib import Path
APP=Path(__file__).resolve().parent

def evidence_identity():
 """Bind a result to its flight image, plant code and source tables."""
 from original_runtime import library_path
 files=[p for p in APP.glob('*.py')]
 files += [APP/'original/programs/Luminary210/Luminary210.bin',library_path('agc'),
           APP/'references/apollo17-lm-landing-load.json',APP/'references/Luminary-GSOP-control-data-1968.pdf']
 return {str(p.relative_to(APP)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}

def run_descent(step_seconds=.01,progress=None):
 if progress is None:progress=lambda *args:None
 from original_runtime import Computer
 from lm_star_alignment import procedure
 from lm_landing_load import blocks
 from agc_p27 import apply_block,apply_physical_state
 from agc_state_units import encode,decode_arithmetic
 c=Computer('Luminary210')
 c.command(dict(command='wire_enable'))
 original_advance=c.advance
 def drain_advance(t,ceil_boundary=False):
  while t>1e-9:
   d=min(t,.1);original_advance(d,ceil_boundary=ceil_boundary);c.command(dict(command='wire_drain'));t-=d
 c.advance=drain_advance
 def advance(t):
  while t>1e-8:
   d=min(t,10);c.advance(d);t-=d
 def keys(text):
  for k in text:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO'}.get(k,k)))
  advance(2)
 def words(a,n):return [c.lib.cpu_memory(x//0o400,x%0o400) for x in range(a,a+n)]
 def vector(a,scale):return [decode_arithmetic(words(a+2*i,2),scale) for i in range(3)]
 p=procedure();t=0
 for e in p['events']:
  advance(e['at']-t);c.lib.cpu_input(e['address'],e['value']);t=e['at']
 advance(p['duration']-t)
 progress('ALIGNED',c.status()['pgns_initialization']['reference_matrix_valid'])
 for b in blocks():
  if b['name']=='TLAND':continue
  apply_block(c,b['address'],b['words'])
 progress('GUIDANCE LOADED')
 for seq in ['V48E','V21E20102E','P','V21E+33000E','P','V34E']:
  keys(seq);progress('DAP',seq,c.status()['dsky'])
 apply_block(c,0o2020,sum([encode(x,2**27) for x in [0.,1737400.,0.]],[]))
 # Synthetic epoch and target; VBRFG* resolved against Apollo-era simulation.
 now=decode_arithmetic(words(0o24,2),2**28/100)
 landing=now+1800
 apply_block(c,0o2026,encode(landing,2**28/100))
 land=[0.,1737400.,0.]

 # Determine target inertial frame through original RP-TO-R calculation.
 keys('RV37E00E');now=decode_arithmetic(words(0o24,2),2**28/100)
 apply_physical_state(c,'CSM',[1396650.,1193900.,0],[-1055.,1234.,0],now)
 apply_physical_state(c,'LM',[1332040.273647754,1138672.239663555,0],[-1086.853366233591,1271.4215776442734,0],now)
 keys('V37E63E');advance(30);land=vector(0o3634,2**24);keys('RV37E00E')
 from lm_landing_frame import landing_frame
 frame=landing_frame(land,[-land[1],land[0],0]);q=frame['stable_to_inertial']
 p=procedure(q);t=0
 for e in p['events']:
  advance(e['at']-t);c.lib.cpu_input(e['address'],e['value']);t=e['at']
 advance(p['duration']-t)
 from lm_star_alignment import assess
 a=assess(dict(passed=True,final_computers=dict(LM=dict(state=c.status()))),body_to_inertial=q)
 progress('LANDING ALIGNMENT',a)
 assert a['passed']

 now=decode_arithmetic(words(0o24,2),2**28/100)
 n=math.hypot(*land);u=[x/n for x in land];tangent=[-u[1],u[0],0.];tn=math.hypot(*tangent);tangent=[x/tn for x in tangent]
 omega=math.sqrt(4.9028e12/(1752400.**3));angle=-omega*(landing-664.4-now)-.27
 r=[1752400*(u[i]*math.cos(angle)+tangent[i]*math.sin(angle)) for i in range(3)]
 v=[1752400*omega*(-u[i]*math.sin(angle)+tangent[i]*math.cos(angle)) for i in range(3)]
 from lunar_environment import LunarEnvironment
 from lm_control_data import mass_properties,timed_rcs_configuration,NAVIGATION_BASE_M,descent_engine_configuration
 from reference_frames import gimbal_angles
 props=mass_properties('descent',1);com=props['com_station_m']
 model=LunarEnvironment(dict(body_to_inertial=q,stable_to_inertial=q,position_m=r,velocity_m_s=v,initial_state_basis='Synthetic source-guidance diagnostic',
  dry_mass_kg=props['mass_kg']-7977.8-266.7,fuel_kg=7977.8,armed=True,main_engine_control='pgns',main_engine_direction_body=[1,0,0],
  descent_engine=descent_engine_configuration(),
  landing_gear=dict(feet_body_m=[[-3,y,z] for y,z in ((2,2),(2,-2),(-2,-2),(-2,2))],stiffness_n_m=50000,damping_n_s_m=5000,friction_coefficient=.8,friction_transition_m_s=.1,maximum_stroke_m=.8,surface_rotation_rad_s=[0,0,0],owner='retained',provenance='Synthetic terminal contact bench; not flight gear'),mass_properties=dict(source_dataset='mit-lm-1968',vehicle_stage='descent'),radar=dict(landing_aperture_body_m=[0,0,0],rendezvous_aperture_body_m=[0,0,0]),
  rcs=timed_rcs_configuration(com,True),rigid_body=dict(inertia_kg_m2=props['inertia_kg_m2'],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[a-b for a,b in zip([3.9116,0,0],com)],provenance='1968 nominal static inertia'),
  descent_gimbal=dict(enabled=True,full_thrust_flex_rad=[.01107,-.01107],thrust_reference_n=46706.33,response_delay_s=.1,rate_rad_s=.00349,limit_rad=.10472,initial_angles_rad=[0,0],pitch_axis_body=[0,1,0],roll_axis_body=[0,0,1],nominal_direction_body=[1,0,0],provenance='1968 nominal gimbal with published 0.1 second drive delay'),
  instrument_locations=dict(pipa_body_m=[a-b for a,b in zip(NAVIGATION_BASE_M,com)],asa_body_m=[0,0,0],provenance='1968 nominal PIPA, synthetic ASA COM')))
 from lm_flight_coupling import PhysicalLmCoupling
 coupling=PhysicalLmCoupling(c,model,original_advance,step_seconds=step_seconds)
 c.advance=coupling.advance
 apply_physical_state(c,'LM',r,v,now)
 from spacecraft_controls import contact_events
 for e in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=True,lr_position_1=True,engine_armed=True,auto_throttle=True)):
  c.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
 keys('V37E63E');advance(30);keys('P');keys('P');keys('P')
 settled=0
 for i in range(240):
  advance(1)
  desired=words(0o3234,3);actual=c.status()['sensors']['cdu']
  from lm_dap_acceptance import control_error
  from reference_frames import multiply,inverse
  sp=lambda word,scale: (-(word^0o77777) if word&0o40000 else word)*scale/16384
  coefficients=[sp(word,1) for word in words(0o3226,2)]
  errors=control_error(multiply(inverse(model.stable),model.attitude),[x*360/32768 for x in desired],coefficients)
  error=max(abs(x) for x in errors)
  limit=sp(words(0o1343,1)[0],45)+sp(words(0o3154,1)[0],45)+2*360/32768
  if i%20==0:progress('CAPTURE',i,errors,limit,model.rate)
  settled=settled+1 if error<limit and max(abs(x) for x in model.rate)<.001 else 0
  if settled>=5:break
 else:raise ValueError('Original R60 maneuver did not settle before crew acceptance')
 progress('ATTITUDE',c.status()['dsky'],[math.degrees(a) for a in gimbal_angles(model.attitude,model.stable)])
 # Diagnostic acknowledgment: retain explicit failure if physical maneuver is incomplete.
 keys('E')
 # Synthetic spherical surface: original crew verb disables the historical terrain correction.
 keys('V68E');c.command(dict(command='key',key='KEY REL'))
 radar_permitted=False
 cutoff=False;landing_confirmation=None
 contact_seconds=0
 trace=[]
 for i in range(1700):
  advance(1);state=c.status()
  if state['dsky']['verb']=='99':keys('P')
  if state['dsky']['noun']=='63' and not radar_permitted:
   keys('V57E');c.command(dict(command='key',key='KEY REL'));radar_permitted=True;progress('CREW LR PERMITTED')
  if state['dsky']['program'] in ('64','66') and model.radar.position==1:
   model.radar.position=2
   for e in contact_events(0,dict(lr_position_1=False,lr_position_2=True)):
    c.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
   progress('CREW LR POSITION 2')
  if model.snapshot()['altitude_m']<5 and not cutoff:
   for e in contact_events(0,dict(engine_armed=False,attitude_auto=False,attitude_hold=True)):
    c.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
   cutoff=True;progress('CREW CONTACT CUTOFF',model.snapshot()['altitude_m'],model.velocity)
  if cutoff and model.landing_gear.last and any(x['normal_force_n']>0 for x in model.landing_gear.last['contacts']):
   contact_seconds+=1
   if contact_seconds>=15:
    keys('RV37E00E');advance(10)
    c.command(dict(command='key',key='KEY REL'))
    keys('V37E68E');advance(15)
    landing_display=c.status()['dsky'];progress('LANDING CONFIRMATION',landing_display)
    if landing_display['program']!='68' or landing_display['noun']!='43':raise ValueError('Original P68 confirmation not reached')
    keys('P');advance(5)
    # LANDJUNK ends at GOTOPOOH/GOPOOFIX, prompting V37; it does not
    # select P00. Preserve that original completion evidence before crew exit.
    landing_confirmation=dict(display=landing_display,after_proceed=c.status()['dsky'])
    if landing_confirmation['after_proceed']['verb']!='37':raise ValueError('P68 did not return to original program selection')
    keys('V37E00E');advance(3)
    progress('LANDED',model.snapshot(),c.status()['dsky'])
    break
  if i%5==0:trace.append(dict(seconds=model.elapsed,program=state['dsky']['program'],position=model.position[:],velocity=model.velocity[:],fuel_kg=model.fuel,attitude=model.attitude[:],rate=model.rate[:]))
  if i%20==0:progress('FLIGHT',i,decode_arithmetic(words(0o24,2),2**28/100),state['dsky'],model.snapshot()['altitude_m'],math.hypot(*model.velocity),model.descent_engine.force,model.fuel,model.rate,model.descent_gimbal.snapshot(), 'CDUD',words(0o3234,3),'UNFC',vector(0o3251,1),'ATT',model.attitude,'R',model.position,'V',model.velocity,'TTF',decode_arithmetic(words(0o3642,2),2**17)/100,'THROTTLE',state['throttle'])


 return dict(landed=contact_seconds>=15,landing_confirmation=landing_confirmation,trace=trace,vehicle=model.snapshot(),computer=c.status(),step_seconds=step_seconds)

def run_ascent(step_seconds=.01,progress=None,*,continuous_epoch=False,continuation=None,landed_stack=False,backup=None,early_cutoff=False):
 if early_cutoff and not (continuous_epoch and landed_stack and backup is not None and continuation is not None):
  raise ValueError('Early cutoff requires continuous backup flight')
 if type(continuous_epoch) is not bool:raise ValueError('Explicit common epoch selection required')
 if continuation is not None and (not callable(continuation) or not continuous_epoch):raise ValueError('Live continuation requires a common mission epoch')
 if progress is None:progress=lambda *args:None
 from original_runtime import Computer
 from lm_star_alignment import procedure
 from lm_landing_load import blocks
 from agc_p27 import apply_block,apply_physical_state
 from agc_state_units import encode,decode_arithmetic
 c=Computer('Luminary210')
 c.command(dict(command='wire_enable'))
 raw_advance=c.advance
 # cFS advances to the first complete CPU cycle at each rational boundary.
 # Match that rule before alignment, crew inputs and physical coupling.
 original_advance=lambda seconds,ceil_boundary=False:raw_advance(seconds,ceil_boundary=True)
 def drain_advance(t,ceil_boundary=False):
  while t>1e-9:
   d=min(t,.1);original_advance(d,ceil_boundary=ceil_boundary);c.command(dict(command='wire_drain'));t-=d
 c.advance=drain_advance
 def advance(t):
  while t>1e-8:
   d=min(t,10);c.advance(d);t-=d
 def keys(text):
  for k in text:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO'}.get(k,k)))
  advance(2)
 def words(a,n):return [c.lib.cpu_memory(x//0o400,x%0o400) for x in range(a,a+n)]
 def vector(a,scale):return [decode_arithmetic(words(a+2*i,2),scale) for i in range(3)]
 p=procedure();t=0
 for e in p['events']:
  advance(e['at']-t);c.lib.cpu_input(e['address'],e['value']);t=e['at']
 advance(p['duration']-t)
 progress('ALIGNED',c.status()['pgns_initialization']['reference_matrix_valid'])
 for b in blocks():
  if b['name']=='TLAND':continue
  apply_block(c,b['address'],b['words'])
 progress('GUIDANCE LOADED')
 for seq in ['V48E','V21E00102E','P','V21E+10876E','P']:
  keys(seq);progress('DAP',seq,c.status()['dsky'])
 apply_block(c,0o2020,sum([encode(x,2**27) for x in [0.,1737400.,0.]],[]))
 # Synthetic epoch and target; conflicting published VBRFG* retained verbatim.
 now=decode_arithmetic(words(0o24,2),2**28/100)
 landing=now+1800
 apply_block(c,0o2026,encode(landing,2**28/100))
 land=[0.,1737400.,0.]

 # Determine target inertial frame through original RP-TO-R calculation.
 keys('RV37E00E');now=decode_arithmetic(words(0o24,2),2**28/100)
 apply_physical_state(c,'CSM',[1396650.,1193900.,0],[-1055.,1234.,0],now)
 apply_physical_state(c,'LM',[1332040.273647754,1138672.239663555,0],[-1086.853366233591,1271.4215776442734,0],now)
 keys('V37E63E');advance(30);land=vector(0o3634,2**24);keys('RV37E00E')
 from lm_landing_frame import landing_frame
 frame=landing_frame(land,[-land[1],land[0],0]);q=frame['stable_to_inertial']
 p=procedure(q);t=0
 for e in p['events']:
  advance(e['at']-t);c.lib.cpu_input(e['address'],e['value']);t=e['at']
 advance(p['duration']-t)
 from lm_star_alignment import assess
 a=assess(dict(passed=True,final_computers=dict(LM=dict(state=c.status()))),body_to_inertial=q)
 progress('LANDING ALIGNMENT',a)
 assert a['passed']


 from lunar_environment import LunarEnvironment
 from lm_control_data import mass_properties,timed_rcs_configuration,NAVIGATION_BASE_M,ascent_engine_configuration
 from lm_flight_coupling import PhysicalLmCoupling
 from spacecraft_controls import contact_events
 props=mass_properties('ascent',1);com=props['com_station_m'];mass=props['mass_kg']
 n=math.hypot(*land);u=[x/n for x in land]
 h=2-mass*(4.9028e12/1737402**2)/(4*50000)
 from lm_lunar_rotation import mean_frame
 from rigid_body import cross
 from reference_frames import rotate,inverse
 now=decode_arithmetic(words(0o24,2),2**28/100)
 rotation=mean_frame(now,0)['angular_velocity_inertial_rad_s']
 r=[(1737400+h)*x for x in u];v=cross(rotation,r)
 config=surface_configuration(r,v,q,rotation)
 if backup is not None:
  if not landed_stack or backup.program!='FP8':raise ValueError('FP8 and landed configuration required')
  from ags_atca import estimate
  config.update(ags_atca=estimate(),asa_gyro_calibration={},main_engine_control='selected')
  config['ascent_engine']['control']='selected'
 if landed_stack:
  from lm_landed_stack import landed
  if not continuous_epoch:raise ValueError('Landed stack requires common epoch')
  model=landed(config,c.lib.cpu_cycles()/float(c.hz))
 else:model=LunarEnvironment(config)
 if continuous_epoch:model.elapsed=c.lib.cpu_cycles()/float(c.hz)
 coupling=PhysicalLmCoupling(c,model,original_advance,step_seconds=step_seconds,backup=backup);c.advance=coupling.advance
 now=decode_arithmetic(words(0o24,2),2**28/100)
 # Put the target CSM orbit through this synthetic launch site, rather than
 # retaining the unrelated equatorial orbit used by the descent setup probe.
 tangent=[-u[1],u[0],0];tn=math.hypot(*tangent);tangent=[a/tn for a in tangent]
 radius=1737400+110000
 target_reference=dict(position_m=[radius*a for a in u],velocity_m_s=[math.sqrt(4.9028e12/radius)*a for a in tangent],seconds=now,frame='Moon-centered inertial',basis='Synthetic 110 km CSM reference initialized before P12; not historical flight')
 apply_physical_state(c,'CSM',target_reference['position_m'],target_reference['velocity_m_s'],now)
 now=decode_arithmetic(words(0o24,2),2**28/100)
 apply_physical_state(c,'LM',model.position,model.velocity,now)
 for e in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=False,attitude_hold=True,engine_armed=True,auto_throttle=True)):
  c.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
 for seq in ['V37E68E','P','V37E12E']:
  keys(seq);advance(3);progress('ASCENT CREW',seq,c.status()['dsky'],model.snapshot()['altitude_m'])
 now=decode_arithmetic(words(0o24,2),2**28/100);t=round(now+180)
 hh=t//3600;mm=t//60%60;ss=t%60
 for seq in [f'V25E+{hh:05d}E+{mm:05d}E+{ss*100:05d}E','P','P']:
  keys(seq);advance(3);progress('ASCENT CREW',seq,c.status()['dsky'])
 if landed_stack:model.launch_enabled=True
 trace=[]
 interruption=None
 for i in range(750):
  if early_cutoff and interruption is None and model.fuel<160 and model.ascent_engine.force>0:
   interruption=dict(seconds=model.elapsed,fuel=model.fuel,force=model.ascent_engine.force,
                     channel30=c.status()['channel30'],program=c.status()['dsky']['program'])
   c.lib.cpu_input(0o30,interruption['channel30']|4)
   progress('Crew disarm during P12',interruption)
  advance(1);st=c.status()
  if st['dsky']['verb']=='99' or (st['dsky']['verb']=='50' and st['dsky']['noun']=='25' and st['dsky']['registers'][0].strip()=='00203'):
   for e in contact_events(0,dict(attitude_auto=True,attitude_hold=False)):
    c.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
   keys('P')
  if i%1==0:trace.append(dict(seconds=model.elapsed,position=model.position[:],velocity=model.velocity[:],fuel_kg=model.fuel,engine_force_n=model.ascent_engine.force,nav_position=vector(0o1217,2**29),nav_velocity=vector(0o1225,2**7*100),dsky=st['dsky']))
  if i%10==0:progress('ASCENT',i,st['dsky'],model.snapshot()['altitude_m'],math.hypot(*model.velocity),model.fuel,model.ascent_engine.snapshot(),model.rate)

 result=dict(trace=trace,vehicle=model.snapshot(),computer=c.status(),step_seconds=step_seconds)
 if landed_stack:result['prelaunch']=getattr(model,'prelaunch',None)
 if continuous_epoch:
  result['mission_context']=dict(target_reference=target_reference,output_cursor=coupling.last_frame,computer_seconds=c.lib.cpu_cycles()/float(c.hz),vehicle_seconds=model.elapsed)
  if abs(result['mission_context']['computer_seconds']-model.elapsed)>1e-7:raise ValueError('Ascent lost common computer/vehicle epoch')
 if continuation is not None:
  if early_cutoff:
   assessment=assess_ascent(result)
   if not interruption or interruption['program']!='12' or assessment['passed'] or assessment.get('errors',{}).get('speed_m_s',0)>=-25 or model.engine or len(model.stage_events)!=1:
    raise ValueError('Expected interrupted P12 burn and real insertion shortfall')
   result['interruption']=interruption
   result['shortfall']=assessment
  elif not assess_ascent(result)['passed']:raise ValueError('Powered-ascent target acquisition required before mission continuation')
  result['continuation']=continuation(c,model,coupling,original_advance,result['mission_context'])
 return result

def assess_ascent(result):
 trace=result['trace']
 cutoff=next((row for before,row in zip(trace,trace[1:]) if before['engine_force_n']>0 and row['engine_force_n']==0),None)
 if cutoff is None:return dict(passed=False,error='No original-program engine cutoff')
 r=cutoff['position'];v=cutoff['velocity'];radius=math.hypot(*r)
 measured=dict(altitude_m=radius-1737400,speed_m_s=math.hypot(*v),radial_m_s=sum(a*b for a,b in zip(r,v))/radius)
 # Independent physical-state comparison with fixed original P12 constants:
 # HINJECT (18288 m), VINJNOM (1679.299 m/s), RDOTDNOM (5.9436 m/s).
 targets=dict(altitude_m=18288.,speed_m_s=1679.299,radial_m_s=5.9436)
 tolerances=dict(altitude_m=50.,speed_m_s=.5,radial_m_s=.5)
 errors={k:measured[k]-targets[k] for k in targets}
 return dict(passed=all(abs(errors[k])<=tolerances[k] for k in errors) and cutoff['fuel_kg']>0,
  physical_state_at_first_post_cutoff_sample=measured,targets=targets,errors=errors,tolerances=tolerances,
  remaining_propellant_kg=cutoff['fuel_kg'],source='Luminary210 P12.agc (VINJNOM/RDOTDNOM) and P70-P71.agc (HINJECT)',
  scope='Nominal original-P12 target acquisition; not historical flight qualification')


def assess_descent(result):
 vehicle=result['vehicle'];rate=math.hypot(*vehicle['velocity_m_s'])
 contacts=vehicle.get('landing_gear',{}).get('last',{}).get('contacts',[])
 confirmation=result.get('landing_confirmation') or {}
 confirmed=confirmation.get('display',{}).get('program')=='68' and confirmation.get('display',{}).get('noun')=='43' and confirmation.get('after_proceed',{}).get('verb')=='37'
 return dict(passed=confirmed and result['landed'] and rate<.05 and vehicle['fuel_kg']>0 and not vehicle['engine_on'] and all(x['normal_force_n']>0 for x in contacts) and bool(contacts) and result['computer']['dsky']['program']=='00',
  terminal_speed_m_s=rate,remaining_propellant_kg=vehicle['fuel_kg'],scope='P63/P64/P66 with crew cutoff and P68; synthetic compliant ground; not historical landing qualification')


if __name__=='__main__':
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('phase',choices=('descent','ascent'))
 parser.add_argument('--step',type=float,default=.01);parser.add_argument('--output',type=Path,required=True)
 parser.add_argument('--verbose',action='store_true');a=parser.parse_args()
 identity=evidence_identity()
 try:
  result=(run_descent if a.phase=='descent' else run_ascent)(a.step,(lambda *args:print(*args,flush=True)) if a.verbose else None)
  result['acceptance']=(assess_descent if a.phase=='descent' else assess_ascent)(result)
 except Exception as error:
  result=dict(acceptance=dict(passed=False,error_type=type(error).__name__,error=str(error)),step_seconds=a.step)
 result['phase']=a.phase;result['source_identity']=identity
 result['source_unchanged_during_run']=identity==evidence_identity()
 if not result['source_unchanged_during_run']:
  result['acceptance']['passed']=False;result['acceptance']['source_error']='Sources changed during execution; rerun the acceptance'
 result['historical_flight_validated']=False
 a.output.parent.mkdir(parents=True,exist_ok=True)
 a.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
 print(json.dumps(result['acceptance']),flush=True)
 raise SystemExit(0 if result['acceptance']['passed'] else 1)


def surface_configuration(r,v,q,rotation):
 from lm_control_data import mass_properties,timed_rcs_configuration,NAVIGATION_BASE_M,ascent_engine_configuration
 from reference_frames import rotate,inverse
 props=mass_properties('ascent',1);com=props['com_station_m']
 config=dict(imu_coarse_servo=dict(rate_rad_s=.2,lag_s=.05,provenance='Engineering estimate; same bounded coarse-servo response as active-LM coupling, not flight calibration'),initial_propulsion='ascent',surface_rotation_rad_s=rotation,body_rate_rad_s=rotate(inverse(q),rotation),body_to_inertial=q,stable_to_inertial=q,position_m=r,velocity_m_s=v,initial_state_basis='Synthetic stationary lunar surface ascent bench',
  dry_mass_kg=props['mass_kg']-2303.4-266.7,fuel_kg=2303.4,armed=True,main_engine_control='pgns',main_engine_direction_body=[math.cos(.02618),0,math.sin(.02618)],
  ascent_engine=ascent_engine_configuration(),mass_properties=dict(source_dataset='mit-lm-1968',vehicle_stage='ascent'),
  radar=dict(landing_aperture_body_m=[0,0,0],rendezvous_aperture_body_m=[0,0,0]),
  rcs=timed_rcs_configuration(com,False),rigid_body=dict(inertia_kg_m2=props['inertia_kg_m2'],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[a-b for a,b in zip([5.91718,0,.09525],com)],provenance='1968 nominal APS geometry'),
  landing_gear=dict(feet_body_m=[[-2,y,z] for y,z in ((2,2),(2,-2),(-2,-2),(-2,2))],stiffness_n_m=50000,damping_n_s_m=5000,friction_coefficient=.8,friction_transition_m_s=.1,maximum_stroke_m=.8,surface_rotation_rad_s=rotation,owner='retained',provenance='Synthetic ascent stand; not LM flight gear'),
  instrument_locations=dict(pipa_body_m=[a-b for a,b in zip(NAVIGATION_BASE_M,com)],asa_body_m=[0,0,0],provenance='1968 nominal PIPA, synthetic ASA COM'))
 return config
