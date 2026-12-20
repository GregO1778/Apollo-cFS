"""Independent checks of a recorded initialized-AGS post-ignition pressure loss."""
import math

def assess(flight):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 def finite(x):return type(x) in (int,float) and math.isfinite(x)
 try:
  need(flight['case']=='pressure-loss-after-ignition','Wrong fault case')
  events=[x for x in flight['commands'] if x.get('event')=='inject_internal_helium_leak']
  need(len(events)==1,'Exactly one leak injection required')
  event=events[0];t=event['seconds'];need(finite(t) and 0<t<10,'Fault must use positive elapsed flight time before crew hold')
  need(finite(event['leak_kg_s']) and event['leak_kg_s']>0,'Positive explicit leak required')
  rows=flight['trace'];need(bool(rows),'Flight samples absent')
  last_time=-1.;last_fuel=math.inf;last_burn=0.;inhibited=[]
  inventory=flight['final']['flight_services']['configuration']['pressurization']['helium_kg']
  for row in rows:
   v=row['vehicle'];seconds=row['seconds'];engine=v['ascent_engine'];service=v['flight_services']
   need(finite(seconds) and seconds>last_time and seconds==v['seconds'],'Invalid sample chronology');last_time=seconds
   fuel=v['fuel_kg'];burn=engine['burned_kg'];force=engine['average_thrust_n']
   need(all(finite(x) and x>=0 for x in (fuel,burn,force)),'Nonfinite or negative physical inventory/thrust')
   need(fuel<=last_fuel+1e-10 and burn>=last_burn-1e-10,'Fuel refill or burned-mass reset');last_fuel=fuel;last_burn=burn
   gas=[service[k] for k in ('helium_storage_kg','helium_tanks_kg','helium_internal_leak_kg')]
   need(all(finite(x) and x>=0 for x in gas) and abs(sum(gas)-inventory)<1e-10,'Internal helium inventory not conserved')
   word=row['ags_ports'][16];requested=not word&0o2000 and bool(word&0o1000)
   if t+.2<=seconds<10 and requested and not service['aps_pressurized'] and force==0 and burn>0:inhibited.append(row)
  need(bool(inhibited),'No observed post-ignition thrust inhibition while FP8 still requests ON')
  if inhibited:
   first=inhibited[0];burn=first['vehicle']['ascent_engine']['burned_kg']
   need(all(x['vehicle']['ascent_engine']['burned_kg']==burn and x['vehicle']['ascent_engine']['average_thrust_n']==0 for x in rows if x['seconds']>=first['seconds']),'Burn resumed after established pressure loss')
  final=flight['final'];need(final==rows[-1]['vehicle'],'Final physical state differs from final flight sample');need(final['seconds']==rows[-1]['seconds'] and abs(final['seconds']-20)<1e-8,'Complete 20-second continuous handoff required')
  need(len(final['stage_events'])==1,'Exactly one physical stage release required')
  returns=[x for x in flight['commands'] if x.get('event')=='crew_return_pgns'];need(len(returns)==1 and returns[0]['seconds']==18,'Crew return handoff missing')
  if returns:need(not returns[0]['channel30']&0o1000 and bool(returns[0]['channel30']&4),'Return must select PGNS with engine disarmed')
  need(flight['clock_evidence']['passed'] is True,'Original clock continuity failed')
  from fractions import Fraction
  for name,rate,limit in [('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)]:
   clock=flight['clock_evidence']['computers'][name];epoch=Fraction(str(flight['attachment_epoch']))
   start=Fraction(clock['start_cycles'])-epoch*rate;end=Fraction(clock['end_cycles'])-(epoch+20)*rate
   need(0<=start<=limit and 0<=end<=limit and abs(end-start)<=limit,'Recorded '+name+' cycles do not cover continuous flight')
 except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,historical_trajectory_validated=False)
