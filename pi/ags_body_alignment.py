"""Original FP8 body-axis alignment with guarded fresh-reference return."""
import copy
from ags_gyro_calibration import flight as gyro_flight
from ags_control_return import execute as return_control,navigation
from ags_qualified_initialization import MATRIX_ADDRESSES
from ags_acquisition import configuration
from cold_physical_recovery import execute as recovery

def flight(s,p,initial,epoch,context):
 prefix=gyro_flight(s,p,initial,epoch,context)
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 def original():return dict(mode=s.memory(0o400),bias_words=[s.memory(n) for n in range(0o540,0o543)],gyro_words=[s.memory(n) for n in range(0o544,0o547)],matrix_words=[s.memory(n) for n in MATRIX_ADDRESSES],ports=state('AGS')['ports'][:])
 def snapshot():return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],mass=p.dry+p.attached+p.fuel+p.rcs.fuel,fuel=p.fuel,rcs_fuel=p.rcs.fuel,engine=p.engine,force=p.rcs.last_force[:],torque=p.rcs.last_torque[:],inertia=copy.deepcopy(p.rigid.inertia),jet_impulses=[j['impulse_n_s'] for j in p.rcs.jets],jet_levels=[j['level'] for j in p.rcs.jets],atca=p.ags_atca.snapshot(),stage_events=copy.deepcopy(p.stage_events))
 before=snapshot();start=s.sequence;advance=s.advance;rows=[];phase='enter';jets=copy.deepcopy(p.rcs.jets)
 contacts=state('LM')['channel32'];bits=sorted(set(j['crew_disable_bit'] for j in jets))
 for bit in bits:contacts &= ~(1<<(bit-1))
 s.command('LM','input',0o32,contacts);s.command('LM','input',0o31,0o77777)
 def observe(seconds):
  from procedure_schedule import tick
  for _ in range(tick(seconds)):
   a=snapshot();lm=state('LM');ags=state('AGS');advance(.02);rows.append(dict(phase=phase,before=a,after=snapshot(),sequence=s.sequence,original_cycles=dict(LM=lm['cycles'],AGS=ags['cycles']),input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],channel5=lm.get('channel5',0),channel6=lm.get('channel6',0),ports=ags['ports'][:],original=original()))
 s.advance=observe
 try:
  s.mode(50000,81920);phase='aligned';observe(10)
  proof=context.observe();physical=snapshot()
  try:navigation(proof,p)
  except ValueError as e:guard=dict(rejected=True,error=str(e),proof=proof,unchanged=snapshot()==physical)
  else:raise ValueError('Body-axis mode bypassed navigation readiness gate')
  phase='inertial';s.mode(0,0)
  aligned=dict(before=before,after=snapshot(),rows=rows,sequence_before=start,sequence_after=s.sequence,original_after=original(),guard=guard,jets=jets,inhibited_channel32=contacts,crew_disable_bits=bits,physical_calibration=False)
  s.advance=advance;s.command('LM','input',0o31,0o37777)
  for bit in bits:contacts |= 1<<(bit-1)
  s.command('LM','input',0o32,contacts)
  returned=return_control(s,p,context)
  return dict(passed=True,prefix=prefix,body_alignment=aligned,return_control=returned)
 finally:
  s.advance=advance;s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777)

def execute(bridge=None):return recovery(bridge,initialization_bytes=configuration(),continuation_navigation=True,flight_continuation=flight)
