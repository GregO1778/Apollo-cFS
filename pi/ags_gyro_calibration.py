"""Original FP8 gyro calibration after physical damping; engineering fixture."""
import copy,math
from cold_physical_recovery import execute as recovery
from ags_calibrated_handoff import flight as prefix_flight
from ags_control_return import execute as return_control
from ags_acquisition import configuration
from ags_qualified_initialization import MATRIX_ADDRESSES

BIAS=[1e-5,-1.5e-5,2e-5]

def calibration_input(case):
 if case=='synthetic':return BIAS[:],None
 if not isinstance(case,str) or not case.startswith('apollo17-'):raise ValueError('Known gyro calibration case required')
 from apollo17_calibration import gyro_profile
 config,source=gyro_profile(case[len('apollo17-'):].replace('-','_'))
 return config['bias_rad_s'],source
def flight(s,p,initial,epoch,context,*,case='synthetic'):
 bias,source=calibration_input(case)
 prefix=prefix_flight(s,p,initial,epoch,context)
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 def original():return dict(mode=s.memory(0o400),bias_words=[s.memory(n) for n in range(0o540,0o543)],gyro_words=[s.memory(n) for n in range(0o544,0o547)],matrix_words=[s.memory(n) for n in MATRIX_ADDRESSES])
 def snapshot():return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],mass=p.dry+p.attached+p.fuel+p.rcs.fuel,fuel=p.fuel,rcs_fuel=p.rcs.fuel,engine=p.engine,force=p.rcs.last_force[:],torque=p.rcs.last_torque[:],inertia=copy.deepcopy(p.rigid.inertia),jet_impulses=[j['impulse_n_s'] for j in p.rcs.jets],jet_levels=[j['level'] for j in p.rcs.jets],atca=p.ags_atca.snapshot(),stage_events=copy.deepcopy(p.stage_events),asa_total=[m.total for m in p.asa],gyro_total=[m.total for m in p.asa_gyro])
 if p.asa_gyro_cal.bias!=[0,0,0] or p.asa_gyro_cal.scale!=[0,0,0] or p.asa_gyro_cal.mount!=[1,0,0,0]:raise ValueError('Known initially unbiased ASA gyro required')
 advance=s.advance;phase='damping';rows=[];micro=[];samples=[];before=snapshot();start=s.sequence;jets=copy.deepcopy(p.rcs.jets);prior_micro=before
 old_deadband=p.ags_atca.config['rate_deadband_rad_s'];old_hold=p.ags_atca.config['minimum_hold_s']
 def observe(seconds):
  from procedure_schedule import tick
  for _ in range(tick(seconds)):
   a=snapshot();lm=state('LM');ags=state('AGS');advance(.02);row=dict(phase=phase,before=a,after=snapshot(),sequence=s.sequence,original_cycles=dict(LM=lm['cycles'],AGS=ags['cycles']),input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],channel5=lm.get('channel5',0),channel6=lm.get('channel6',0),ports=ags['ports'][:],original=original());rows.append(row)
   if phase=='calibration' and len(rows)%50==0:samples.append(dict(sequence=s.sequence,physical=row['after'],original=row['original']))
 def substep(i,t,plant,signal):
  nonlocal prior_micro
  lm=state('LM');ags=state('AGS');b=snapshot();micro.append(dict(before=prior_micro,after=b,index=i,sequence=s.sequence,input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],ports=ags['ports'][:],signal=copy.deepcopy(signal)));prior_micro=b
 s.advance=observe
 try:
  p.ags_atca.config.update(rate_deadband_rad_s=.0005,minimum_hold_s=.014)
  s.command('LM','input',0o30,state('LM')['channel30']|0o1014);s.command('LM','input',0o31,0o37777)
  context.set_physical_resolution(10,substep);observe(10);context.set_physical_resolution()
  damped=snapshot();damping=dict(before=before,after=damped,rows=rows[:],microsteps=micro,jets=jets,sequence_before=start,sequence_after=s.sequence,estimated_deadband_rad_s=.0005,estimated_minimum_hold_s=.014)
  if max(map(abs,p.rate))>math.radians(.1):raise ValueError('Physical gyro-calibration rate envelope exceeded')
  p.ags_atca.config.update(rate_deadband_rad_s=old_deadband,minimum_hold_s=old_hold)
  s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o77777)
  contacts=state('LM')['channel32'];bits=sorted(set(j['crew_disable_bit'] for j in p.rcs.jets))
  for bit in bits:contacts &= ~(1<<(bit-1))
  s.command('LM','input',0o32,contacts);p.asa_gyro_cal.bias[:]=bias
  phase='calibration';rows=[];samples=[];cal_before=snapshot();cal_original=original();cal_start=s.sequence
  for contact in (0o757777,0o777777):s.command('AGS','input',5,contact);observe(1.1)
  s.command('AGS','deda_buffer',0o400,60000);observe(310)
  g=dict(before=cal_before,after=snapshot(),rows=rows,samples=samples,sequence_before=cal_start,sequence_after=s.sequence,original_before=cal_original,original_after=original(),case=case,injected_bias_rad_s=bias[:],source_provenance=source,inhibited_channel32=contacts,crew_disable_bits=bits,requires_navigation_refresh=True,physical_calibration=False)
  if g['original_after']['mode']!=0:raise ValueError('Gyro calibration did not return automatically')
  s.advance=advance
  s.command('LM','input',0o31,0o37777)
  # Restore each crew jet group before the normal guarded navigation/control return.
  for bit in bits:contacts |= 1<<(bit-1)
  s.command('LM','input',0o32,contacts)
  returned=return_control(s,p,context)
  return dict(passed=True,prefix=prefix,damping=damping,gyro_calibration=g,return_control=returned)
 finally:
  context.set_physical_resolution();s.advance=advance;p.ags_atca.config.update(rate_deadband_rad_s=old_deadband,minimum_hold_s=old_hold)
  s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777)

def execute(bridge=None,*,case='synthetic'):
 calibration_input(case)
 return recovery(bridge,initialization_bytes=configuration(),continuation_navigation=True,flight_continuation=lambda *args:flight(*args,case=case))
