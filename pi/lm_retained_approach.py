"""Continue original powered LM into live CM/LM rendezvous.

Synthetic pre-P12 CM reference, estimated crew/ground P27/P30 inputs; no
physical endpoint replacement, no original memory patch or historical claim.
"""
def continue_flight(cm,last,lm,model,coupling,raw,context,progress=None,*,cm_configuration=None,depart_after_docking=False):
 if type(depart_after_docking) is not bool:raise ValueError("Explicit post-docking departure selection required")
 from lm_cm_retained_handoff import attach
 active=attach(cm,lm,model,coupling,raw,context,last,cm_configuration=cm_configuration)
 from cm_active_lm_handoff import AdvanceProxy
 from cm_continuous_approach import continuation as approach
 from spacecraft_controls import contact_events
 from kepler_reference import propagate
 from agc_p27 import apply_physical_state
 from agc_state_units import decode_arithmetic
 import math
 raw_cm=cm.advance;raw_command=cm.command
 active.link.cm=AdvanceProxy(cm,raw_cm)
 def advance(seconds,ceil_boundary=False):
  if abs(round(seconds/.02)*.02-seconds)>1e-8:raise ValueError('Shared crew interval must be 20 ms aligned')
  for _ in range(round(seconds/.02)):active.link.step()
 from coupled_crew_commands import CoupledCrewCommands
 command=CoupledCrewCommands(raw_command,cm.status,lambda key:active.link.key('CM',key),advance)
 cm.advance=advance;cm.command=command
 def keys(text,target='CM'):
  for k in text:active.link.key(target,{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO','K':'KEY REL'}.get(k,k))
  advance(.2)
 def wait_display(program,verb,noun,timeout=90):
  for _ in range(round(timeout/.2)):
   d=cm.status()['dsky']
   if (d['program'],d['verb'],d['noun'])==(program,verb,noun):
    advance(1.);d=cm.status()['dsky']
    if (d['program'],d['verb'],d['noun'])==(program,verb,noun):return
   advance(.2)
  raise ValueError('Original CM display timeout '+str(cm.status()['dsky']))
 def finish_program():
  keys('P')
  for _ in range(150):
   if cm.status()['dsky']['verb']=='37':break
   advance(.2)
  else:raise ValueError('Original CM did not request next program')
  advance(1.);keys('00E')
  for _ in range(150):
   if cm.status()['dsky']['program']=='00':advance(1.);return
   advance(.2)
  raise ValueError('Original CM did not enter P00')
 def target_at(epoch):return propagate(model.position,model.velocity,epoch-model.elapsed,model.mu)
 try:
  for e in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=False,attitude_hold=True,engine_armed=False)):
   lm.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
  keys('RV37E00E','LM');keys('RV37E00E')
  now=decode_arithmetic([cm.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
  loads=apply_physical_state(cm,'CSM',active.cm.position,active.cm.velocity,now,'moon')
  if progress:progress(dict(name='retained_approach_attachment',seconds=active.cm.seconds,range_m=math.dist(active.cm.position,model.position)))
  result=approach(cm,active.cm,advance,keys,wait_display,finish_program,target_at,raw_cm,progress,active_lm=True,retained_active=active,sphere='moon')
  result['retained_handoff_checks']=active.checks;result['initial_cm_state_load']=loads
  if depart_after_docking and result['passed']:
   from cm_post_docking_departure import execute as withdraw
   result['post_docking_departure']=withdraw(cm,active,advance,progress)
   result['passed'] &= result['post_docking_departure']['passed']
  return result
 finally:cm.advance=raw_cm;cm.command=raw_command

