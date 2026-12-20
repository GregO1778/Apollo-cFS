"""Original FP8 acquisition following continuous erased-core recovery.

Synthetic companion and estimated hardware; not historical flight calibration.
"""
import copy,json,math
from ags_qualified_initialization import configuration as base_configuration
from cold_physical_recovery import execute as recovery
from cold_powered_flight import execute as powered
from agc_state_units import decode_arithmetic
from v47_orbit_reference import propagate
from reference_frames import rotate

MAX_RANGE_M=((1<<17)-1)*32*.3048 # FP8 FLTR RR B22, signed 18-bit.

def check_range(position,target):
 if len(position)!=3 or len(target)!=3 or not all(type(x) in (int,float) and math.isfinite(x) for x in (*position,*target)):
  raise ValueError('Finite physical acquisition vectors required')
 distance=math.dist(position,target)
 if not 0<distance<MAX_RANGE_M:raise ValueError('Companion outside original FP8 B22 acquisition range')
 return distance

def configuration(angle=.3):
 if type(angle) not in (int,float) or not math.isfinite(angle):raise ValueError('Finite companion angle required')
 cfg=json.loads(base_configuration())
 for computer in cfg['computers'].values():
  lm=computer['states']['LM'];csm=computer['states']['CSM']
  for field in ('position_m','velocity_m_s'):
   x,y,z=lm[field]
   csm[field]=[math.cos(angle)*x-math.sin(angle)*y,math.sin(angle)*x+math.cos(angle)*y,z]
  check_range(lm['position_m'],csm['position_m'])
 cfg['name']='Synthetic nearby companion for original FP8 acquisition qualification'
 return json.dumps(cfg,sort_keys=True).encode()

def continuation(s,p,initial,epoch,*,selection='companion'):
 if selection not in ('companion','thrust'):raise ValueError('Known original acquisition selection required')
 prefix=powered(s,p,initial,epoch);advance=s.advance;rows=[];phase='prepare'
 words=initial['initialization']['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
 matrix=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
 cfg=initial['configuration']['computers']['LM']['states']['CSM'];companion=propagate(cfg['position_m']+cfg['velocity_m_s'],epoch+p.elapsed)
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 def target():return [sum(matrix[i][j]*companion[j] for j in range(3)) for i in range(3)]
 def snapshot():
  return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],mass=p.dry+p.attached+p.fuel+p.rcs.fuel,fuel=p.fuel,rcs_fuel=p.rcs.fuel,stage_events=copy.deepcopy(p.stage_events),**(dict(desired=[s.memory(n) for n in range(0o374,0o377)]) if selection=='thrust' else {}),engine=p.engine,force=p.rcs.last_force[:],torque=p.rcs.last_torque[:],inertia=copy.deepcopy(p.rigid.inertia),jet_impulses=[j['impulse_n_s'] for j in p.rcs.jets],jet_levels=[j['level'] for j in p.rcs.jets],atca=p.ags_atca.snapshot(),csm=target())
 start=s.sequence;before=snapshot();jets=copy.deepcopy(p.rcs.jets)
 def observe(seconds):
  nonlocal companion
  from procedure_schedule import tick
  for _ in range(tick(seconds)):
   check_range(p.position,target());a=snapshot();lm=state('LM');ags=state('AGS');mode=s.memory(0o400);selector=s.memory(0o507)
   advance(.02);companion=propagate(companion,.02,.02)
   rows.append(dict(phase=phase,before=a,after=snapshot(),sequence=s.sequence,original_cycles=dict(LM=lm['cycles'],AGS=ags['cycles']),input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],channel5=lm.get('channel5',0),channel6=lm.get('channel6',0),ports=ags['ports'][:],mode=mode,selector=selector))
   check_range(p.position,target())
 s.advance=observe
 try:
  # Validate before original mode entry; leave engine disarmed throughout.
  check_range(p.position,target());s.mode(20000,32768)
  if selection=='thrust':
   for contact in (0o757777,0o777777):s.command('AGS','input',5,contact);observe(1.1)
   s.command('AGS','deda_buffer',0o507,10000);observe(3)
   if s.memory(0o507)!=16384:raise ValueError('Original thrust selector entry failed')
  p.ags_atca.config['mode_control']='auto'
  s.command('LM','input',0o30,state('LM')['channel30']|0o1000|0o14);s.command('LM','input',0o31,0o77777)
  phase='acquisition';observe(90)
  acquired=snapshot();direction=[x-y for x,y in zip(target(),p.position)];z=rotate(p.attitude,[0,0,1])
  reference_words=state('LM')['pgns_initialization']['reference_matrix']
  if selection=='thrust':
   from cold_navigation_reference import transform
   from v47_cfs_acceptance import signed18
   direction=[signed18(v)/65536 for v in acquired['desired']]
   z=transform(dict(expected_reference=matrix,reference_words=reference_words),z+[0,0,0])[:3]
  length=math.hypot(*direction)*math.hypot(*z)
  if not length:raise ValueError('Invalid acquisition direction')
  angle=math.degrees(math.acos(max(-1,min(1,sum(x*y/length for x,y in zip(z,direction))))))
  if angle>=2 or max(map(abs,p.rate))>=.02:raise ValueError('Original acquisition did not settle within fixed pointing/rate limits')
  s.command('LM','input',0o31,0o37777);p.ags_atca.config['mode_control']='attitude_hold';s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000)
  phase='handback';observe(2)
  return dict(passed=True,powered=prefix,acquisition=dict(selection=selection,reference_words=reference_words,before=before,after=snapshot(),acquired=acquired,rows=rows,jets=jets,sequence_before=start,sequence_after=s.sequence,attachment_epoch=epoch,pointing_deg=angle,original_cycles_after={n:state(n)['cycles'] for n in ('LM','AGS')},physical_calibration=False))
 finally:
  s.advance=advance
  s.command('LM','input',0o30,state('LM')['channel30']|0o14);s.command('LM','input',0o31,0o37777);p.ags_atca.config['mode_control']='attitude_hold'

def execute(bridge=None,*,selection='companion'):
 if selection not in ('companion','thrust'):raise ValueError('Known original acquisition selection required')
 return recovery(bridge,flight_continuation=lambda *args:continuation(*args,selection=selection),initialization_bytes=configuration())
