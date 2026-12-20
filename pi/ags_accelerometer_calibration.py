"""Original FP8 function 7 with declared ASA bias and physical jet isolation.

An engineering calibration fixture. Navigation must be refreshed before any
subsequent AGS flight handoff; this case ends disarmed under PGNS selection.
"""
import copy
from cold_physical_recovery import execute as recovery
from cold_powered_flight import execute as powered
from ags_acquisition import configuration
from ags_qualified_initialization import MATRIX_ADDRESSES

BIASES={'positive-x':[.02,-.015,.01],'negative-x':[-.02,.015,-.01]}
REPORTED_CASES={'apollo17-flight-load':'flight_load','apollo17-system-activation':'system_activation','apollo17-post-ascent':'post_ascent','apollo17-post-docking':'post_docking'}

def calibration_input(case):
 if case in BIASES:return BIASES[case][:],None
 if case not in REPORTED_CASES:raise ValueError('Known calibration case required')
 from apollo17_calibration import profile
 config,source=profile('flight_load',REPORTED_CASES[case])
 return config['asa_calibration']['bias_m_s2'],source


def continuation(s,p,initial,epoch,*,case='positive-x'):
 bias,provenance=calibration_input(case)
 prefix=powered(s,p,initial,epoch);advance=s.advance;rows=[];samples=[]
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 def original():return dict(mode=s.memory(0o400),bias_words=[s.memory(n) for n in range(0o540,0o543)],gyro_words=[s.memory(n) for n in range(0o544,0o547)],matrix_words=[s.memory(n) for n in MATRIX_ADDRESSES])
 def snapshot():return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],mass=p.dry+p.attached+p.fuel+p.rcs.fuel,fuel=p.fuel,rcs_fuel=p.rcs.fuel,engine=p.engine,force=p.rcs.last_force[:],torque=p.rcs.last_torque[:],asa_total=[m.total for m in p.asa],stage_events=copy.deepcopy(p.stage_events))
 if p.asa_cal.bias!=[0,0,0] or p.asa_cal.scale!=[0,0,0] or p.asa_cal.mount!=[1,0,0,0] or p.instrument_offsets['asa']!=[0,0,0]:raise ValueError('Known initially unbiased, centered ASA required')
 p.ags_atca.config['mode_control']='attitude_hold';s.command('LM','input',0o31,0o77777)
 contacts=state('LM')['channel32'];bits=sorted(set(j['crew_disable_bit'] for j in p.rcs.jets))
 for bit in bits:contacts &= ~(1<<(bit-1))
 s.command('LM','input',0o32,contacts);p.asa_cal.bias[:]=bias
 before=snapshot();initial_original=original();start=s.sequence;initial_cycles={n:state(n)['cycles'] for n in ('LM','AGS')}
 def observe(seconds):
  from procedure_schedule import tick
  for _ in range(tick(seconds)):
   a=snapshot();lm=state('LM');ags=state('AGS');advance(.02)
   b=snapshot();rows.append(dict(before=a,after=b,sequence=s.sequence,original_cycles=dict(LM=lm['cycles'],AGS=ags['cycles']),input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],mode=s.memory(0o400),bias_words=[s.memory(n) for n in range(0o540,0o543)]))
   if len(rows)%50==0:samples.append(dict(sequence=s.sequence,physical=b,original=original()))
 s.advance=observe
 try:
  s.mode(70000,114688);observe(310)
  final_original=original()
  if final_original['mode']!=0:raise ValueError('Original calibration did not return to attitude hold')
  return dict(passed=True,powered=prefix,calibration=dict(case=case,injected_bias_m_s2=bias[:],source_provenance=provenance,crew_disable_bits=bits,inhibited_channel32=contacts,before=before,after=snapshot(),original_before=initial_original,original_after=final_original,rows=rows,samples=samples,sequence_before=start,sequence_after=s.sequence,original_cycles_before=initial_cycles,original_cycles_after={n:state(n)['cycles'] for n in ('LM','AGS')},attachment_epoch=epoch,requires_navigation_refresh=True,physical_calibration=False))
 finally:
  s.advance=advance;s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777)

def execute(bridge=None,*,case='positive-x'):
 calibration_input(case) # Validate source identity before running any computer.
 return recovery(bridge,initialization_bytes=configuration(),flight_continuation=lambda *args:continuation(*args,case=case))
