"""Continuous original calibration, fresh navigation and disarmed control return.

Declared one-hour lunar engineering fixture; not historical hardware calibration.
"""
import copy,math
from cold_physical_recovery import execute as recovery
from ags_accelerometer_calibration import continuation,BIASES
from ags_acquisition import configuration
from guidance_recovery_gate import propagate
from cold_navigation_reference import transform
from guidance_sensor_recovery import qualified
from guidance_hardware_contacts import healthy

def navigation(proof,p):
 epoch=proof['attachment_epoch']+p.elapsed;delta=proof['navigation_epoch']+proof['ags_k_seconds']-epoch;age=epoch-proof['load_epoch']
 if not 0<=age<=300 or abs(delta)>2.1:raise ValueError('Navigation age/epoch invalid')
 y=transform(proof['cold_navigation']['alignment'],propagate(p.position+p.velocity,delta,p.mu));errors=[a-b for a,b in zip(proof['navigation_state'],y)];bounds=[512*.3048+.001*age**2]*3+[.5*.3048+.002*age]*3
 ok=abs(proof['seconds']-p.elapsed)<1e-8 and proof['lm']['pgns_initialization']['reference_matrix_valid']==1 and all(abs(e)<=b for e,b in zip(errors,bounds)) and qualified(proof['sensor_delivery'],p.elapsed) and proof['transfer']['passed'] and proof['transfer']['data_consumed'] and proof['ags_mode']==0
 if not ok:raise ValueError('Fresh navigation qualification failed')
 return dict(passed=ok,errors=errors,bounds=bounds,age=age,epoch_offset=delta)

def flight(s,p,initial,epoch,context,*,case='positive-x'):
 c=continuation(s,p,initial,epoch,case=case)
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 def snapshot():return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],mass=p.dry+p.attached+p.fuel+p.rcs.fuel,fuel=p.fuel,rcs_fuel=p.rcs.fuel,engine=p.engine,force=p.rcs.last_force[:],torque=p.rcs.last_torque[:],inertia=copy.deepcopy(p.rigid.inertia),jet_impulses=[j['impulse_n_s'] for j in p.rcs.jets],jet_levels=[j['level'] for j in p.rcs.jets],atca=p.ags_atca.snapshot(),stage_events=copy.deepcopy(p.stage_events))
 rows=[];before=snapshot();start=s.sequence;jets=copy.deepcopy(p.rcs.jets);advance=s.advance
 phase='navigation-refresh'
 def observe(seconds):
  for _ in range(round(seconds*50)):
   a=snapshot();lm=state('LM');ags=state('AGS');advance(.02);rows.append(dict(phase=phase,before=a,after=snapshot(),sequence=s.sequence,original_cycles=dict(LM=lm['cycles'],AGS=ags['cycles']),input30=lm['channel30'],input31=lm['input31'],input32=lm['channel32'],channel5=lm.get('channel5',0),channel6=lm.get('channel6',0),ports=ags['ports'][:],mode=s.memory(0o400),bias_words=[s.memory(n) for n in range(0o540,0o543)]))
 s.advance=observe
 try:
  c['navigation_refresh']=context.refresh();proof=c['navigation_refresh']['proof'];c['navigation_acceptance']=navigation(proof,p)
  if not healthy(p.ags_atca.config) or not p.ags_atca.config['powered'] or p.ags_atca.config['failed'] or not p.flight_services.can_sustain_guidance(.02) or not p.rcs.enabled or p.rcs.fuel<=0 or p.engine:raise ValueError('Control hardware unavailable')
  for bit in set(j['crew_disable_bit'] for j in p.rcs.jets):
   if not state('LM')['channel32']&(1<<(bit-1)):raise ValueError('Crew jet isolation remains selected')
  phase='centered'
  p.ags_atca.config['mode_control']='attitude_hold';s.command('LM','input',0o30,state('LM')['channel30']|0o1014);s.command('LM','input',0o31,0o37777);observe(2)
  phase='original-hold';s.command('LM','input',0o31,0o77777);observe(30)
  phase='handback';s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777);observe(2)
  final_proof=context.observe();c['control_handoff']=dict(before=before,after=snapshot(),rows=rows,jets=jets,sequence_before=start,sequence_after=s.sequence,proof=final_proof,navigation=navigation(final_proof,p));return c
 finally:
  s.advance=advance
  s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777)

def execute(bridge=None,*,case='positive-x'):
 if case not in BIASES:raise ValueError('Known calibration case required')
 return recovery(bridge,initialization_bytes=configuration(),continuation_navigation=True,flight_continuation=lambda *args:flight(*args,case=case))
