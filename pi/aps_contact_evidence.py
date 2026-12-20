"""Independent audit of estimated downstream APS ON/OFF command-contact faults."""
from fractions import Fraction
CASES=('aps-on-open','aps-off-asserted','aps-off-open','aps-on-asserted')
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  case=f['case'];need(case in CASES,'Unknown contact case');end=f['final'];rows=f['trace'];burn=case in ('aps-off-open','aps-on-asserted')
  name='on' if case in ('aps-on-open','aps-on-asserted') else 'off';fault='stuck_deasserted' if case.endswith('open') else 'stuck_asserted';expected={name:fault}
  need(len(rows)==100 and len(end['stage_events'])==1,'Incomplete staged flight history')
  need((end['ascent_engine']['burned_kg']>0)==burn,'Incorrect powered response')
  need(end['ascent_engine']['average_thrust_n']==0 and not end['ascent_engine']['maintained_on'],'Final cutoff absent')
  need(end['flight_services']['descent_disconnected'],'Power/staging handoff absent')
  original_on=False;conflict=False;fuel=end['configuration']['fuel_kg'];rcs=end['configuration']['rcs']['fuel_kg'];disarm=None
  if case=='aps-off-open':
   failed=[e for e in f['commands'] if e.get('event')=='off_contact_failed_to_cutoff'];crew=[e for e in f['commands'] if e.get('event')=='crew_disarms_failed_off_contact']
   need(len(failed)==len(crew)==1,'Failed OFF and independent disarm not both observed')
   e=failed[0];c=e['ascent_engine']['command_contacts'];need(not e['ags_ports'][16]&0o1000 and c['raw_off'] and not c['effective_off'] and e['ascent_engine']['average_thrust_n']>0,'OFF failure not measured under thrust')
   disarm=crew[0]['seconds'];need(abs(disarm-e['seconds'])<1e-8 and crew[0]['channel30']&4,'Disarm not applied at next boundary')
  if case=='aps-on-asserted':
   crew=[e for e in f['commands'] if e.get('event')=='crew_disarms_stuck_auto'];need(len(crew)==1 and crew[0]['channel30']&4,'Independent disarm missing');disarm=crew[0]['seconds']
  for i,row in enumerate(rows,1):
   v=row['vehicle'];e=v['ascent_engine'];c=e['command_contacts'];lm=row['actuator_lm_input'];ags=row['actuator_ags_input'];selected=bool(lm['channel30']&0o1000)
   raw=(not bool(ags&0o2000),not bool(ags&0o1000)) if selected else (bool(lm['channel11']&0o10000),bool(lm['channel11']&0o20000))
   need((c['raw_on'],c['raw_off'])==raw,'Recorded contacts differ from original command words')
   need(c['faults']==expected,'Contact fault changed');on=raw[0] if name!='on' else fault=='stuck_asserted';off=raw[1] if name!='off' else fault=='stuck_asserted'
   need((c['effective_on'],c['effective_off'])==(on,off),'Incorrect relay-contact response')
   need(e['conflicting_commands']==(on and off),'Conflict telemetry incorrect')
   original_on |= raw[0] and not raw[1];conflict |= on and off
   need(abs(row['seconds']-i*.2)<1e-8,'Wrong sample epoch')
   need(0<=v['fuel_kg']<=fuel and 0<=v['rcs']['fuel_kg']<=rcs,'Inventory refill');fuel=v['fuel_kg'];rcs=v['rcs']['fuel_kg']
   if off or lm['channel30']&4 or not burn:need(e['average_thrust_n']==0,'OFF/disarm/inhibition did not stop thrust')
   if disarm is not None and row['seconds']>disarm+1e-8:need(e['average_thrust_n']==0 and lm['channel30']&4,'Disarm not retained')
   if burn:need(v['ags_atca']['effective_mode']=='auto','Mode change masked contact failure')
  need(original_on,'Original positive ignition never observed')
  if case.endswith('asserted'):need(conflict,'OFF-dominant conflicting contacts not exercised')
  need(not rows[-1]['lm_channel30']&0o1000,'PGNS handback absent')
  for name,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));a=c['start_cycles']-epoch*rate;b=c['end_cycles']-(epoch+20)*rate;need(0<=a<=limit and 0<=b<=limit,'Original clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
