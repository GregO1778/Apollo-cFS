"""Independent trace checks for declared EDS faults during original FP8 abort."""
import math
from fractions import Fraction
from ags_staging_faults import CASES,ACTIONS

def assess(flight):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 def finite(x):return type(x) in (int,float) and math.isfinite(x)
 try:
  definition=CASES[flight['case']];final=flight['final'];cfg=final['configuration'];channels=cfg['staging_sequence']['channels']
  need(set(channels)=={'A','B'},'Both EDS channels required')
  for name,c in channels.items():
   need(c['powered'] is (name not in definition['unpowered']),'Declared EDS supply differs')
   need(c['failures']=={k:k in definition['failures'].get(name,()) for k in ACTIONS},'Declared actuator fault differs')
  live=lambda k:[n for n,c in channels.items() if c['powered'] and not c['failures'][k]]
  released=bool(live('structural_release') and live('cable_cut'));deadfaced=bool(live('deadface'))
  initial=cfg['fuel_kg'];last_time=-1.;last_fuel=initial;last_burn=0.;on_seen=False
  rows=flight['trace'];need(bool(rows),'Missing physical trace')
  gas_inventory=cfg['flight_services']['pressurization']['helium_kg']
  for row in rows:
   v=row['vehicle'];t=row['seconds'];engine=v['ascent_engine'];fuel=v['fuel_kg'];burn=engine['burned_kg'];force=engine['average_thrust_n']
   need(finite(t) and t>last_time and t==v['seconds'],'Nonmonotone physical time');last_time=t
   need(all(finite(x) and x>=0 for x in (fuel,burn,force)),'Invalid inventory or thrust')
   need(fuel<=last_fuel+1e-9 and burn>=last_burn-1e-9 and abs(fuel+burn-initial)<1e-6,'Refill, burn reset or propellant imbalance');last_fuel=fuel;last_burn=burn
   need(len(v['stage_events'])<=1,'Duplicate structural release')
   if not v['stage_events']:need(burn==0 and force==0,'APS fired before physical release')
   service=v['flight_services']
   need(service['descent_disconnected']==bool(v['staging_sequence']['deadfaced'] or v['stage_events']),'Descent feed does not match physical connection at trace epoch')
   gas=[service[k] for k in ('helium_storage_kg','helium_tanks_kg','helium_internal_leak_kg')]
   need(all(finite(x) and x>=0 for x in gas) and abs(sum(gas)-gas_inventory)<1e-9,'Pressurant imbalance')
   word=row['ags_ports'][16];need(type(word) is int and 0<=word<=0o777777,'Invalid original AGS word');on_seen |= not word&0o2000 and bool(word&0o1000)
  need(on_seen,'Original FP8 never requested ignition')
  need(final==rows[-1]['vehicle'] and abs(final['seconds']-20)<1e-8,'Incomplete flight or substituted final state')
  seq=final['staging_sequence'];service=final['flight_services'];fires=[e['seconds'] for e in final['ces_sequence']['events'] if e['event']=='ces_stage_fire']
  need(len(fires)==1,'Exactly one CES fire required');need(seq['deadfaced']==deadfaced,'Deadface result differs from available hardware')
  need(len(final['stage_events'])==int(released),'Wrong physical release outcome');need(service['descent_disconnected']==(released or deadfaced),'Wrong descent-feed connection')
  need(all(e.get('channel') not in definition['unpowered'] for e in seq['events']),'Unpowered EDS circuit fired')
  for name,state in seq['channels'].items():
   for k in ACTIONS:need(state['cut' if k=='cable_cut' else k]==(name in live(k)),'Actuator result does not match fault/power declaration')
  cuts=[e for e in service['events'] if e['event']=='descent_supply_cut_at_separation']
  if released:
   event=final['stage_events'][0];delay=min(channels[n]['k3_delay_s']+channels[n]['k4_delay_s'] for n in live('cable_cut'))
   need(bool(fires) and abs(event['seconds']-fires[0]-delay)<1e-8,'Incorrect redundant relay release timing')
   need(final['released_body'] is not None and final['ascent_engine']['burned_kg']>0,'No real released body or powered ascent')
   need(len(cuts)==int(not deadfaced),'Physical-cut cause does not distinguish deadface failure')
   if cuts:need(cuts[0]['seconds']==event['seconds'],'Physical electrical break not at actual separation')
  else:need(final['released_body'] is None and final['fuel_kg']==initial and not cuts,'Failed release fabricated separation or consumed APS inventory')
  returns=[e for e in flight['commands'] if e.get('event')=='crew_return_pgns'];need(len(returns)==1 and returns[0]['seconds']==18 and not returns[0]['channel30']&0o1000 and bool(returns[0]['channel30']&4),'Disarmed PGNS return missing')
  need(final['ascent_engine']['average_thrust_n']==0 and not final['ascent_engine']['maintained_on'],'Final thrust or stale ignition latch')
  for name,rate,limit in [('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)]:
   clock=flight['clock_evidence']['computers'][name];epoch=Fraction(str(flight['attachment_epoch']));start=Fraction(clock['start_cycles'])-epoch*rate;end=Fraction(clock['end_cycles'])-(epoch+20)*rate
   need(0<=start<=limit and 0<=end<=limit and abs(end-start)<=limit,'Original '+name+' clock discontinuity')
 except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,historical_trajectory_validated=False)
