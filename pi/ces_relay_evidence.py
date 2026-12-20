"""Independent ledger audit of explicit estimated CES relay fault flights."""
from fractions import Fraction
CASES=('ces-interrupted-cancelled','ces-delay-open','ces-fire-open','ces-delay-bypass')
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  case=f['case'];need(case in CASES,'Unknown relay case');v=f['final'];c=v['ces_sequence'];fault=case[4:].replace('-','_')
  if case!='ces-interrupted-cancelled':need(c['configuration']['faults']=={fault:True},'Fault injection changed')
  else:
   need(not c['configuration'].get('faults'),'Unexpected relay fault')
   power=[e for e in c['events'] if e['event'] in ('ces_power_lost','ces_power_restored')]
   need(len(power)==2 and power[0]['event']=='ces_power_lost' and power[1]['event']=='ces_power_restored' and abs(power[1]['seconds']-power[0]['seconds']-.2)<1e-8,'Missing interrupted relay interval')
   releases=[e for e in f['commands'] if e.get('event')=='crew_releases_abort_during_ces_outage']
   need(len(releases)==1 and releases[0]['seconds']==power[0]['seconds'] and releases[0]['channel30']&0o10,'Crew cancellation not at outage boundary')
   need(c['deadline_s'] is None and c['abort_latched'],'Cancelled relay rearmed or lost shutdown latch')
  events=c['events'];latch=[e['seconds'] for e in events if e['event']=='abort_stage_latched'];fire=[e['seconds'] for e in events if e['event']=='ces_stage_fire']
  need(len(latch)==1,'Missing or repeated original-request latch')
  ignition=[r for r in f['trace'] if not r['ags_ports'][16]&0o2000 and r['ags_ports'][16]&0o1000]
  ignition += [dict(seconds=e['seconds'],ags_ports=e['observed_ags_ports']) for e in f['commands'] if 'observed_ags_ports' in e and not e['observed_ags_ports'][16]&0o2000 and e['observed_ags_ports'][16]&0o1000]
  need(bool(ignition),'Original FP8 ignition request absent')
  need(latch[0]>=ignition[0]['seconds']-.2,'Relay latch preceded original request')
  released=case=='ces-delay-bypass'
  need(len(fire)==int(released) and len(v['stage_events'])==int(released),'Unexpected staging/fire')
  if released:
   transfer=[e['seconds'] for e in v['flight_services']['events'] if e['event']=='ascent_supply_connected']
   need(len(transfer)==1 and abs(transfer[0]-latch[0]-v['configuration']['flight_services']['transfer_delay_s'])<1e-8,'Ascent transfer timing differs')
   need(len(transfer)==1 and abs(fire[0]-transfer[0])<1e-8,'Bypassed relay violated ascent-transfer boundary')
   need(v['ascent_engine']['burned_kg']>0 and v['flight_services']['descent_disconnected'],'Powered staged handoff absent')
  else:
   need(v['ascent_engine']['burned_kg']==0 and not v['flight_services']['descent_disconnected'] and v['released_body'] is None,'Open relay allowed unsafe handoff')
   need(v['fuel_kg']==v['configuration']['fuel_kg'],'Unstaged fuel changed')
  need(v['ascent_engine']['average_thrust_n']==0 and not v['ascent_engine']['maintained_on'],'Final engine not cut off')
  for name,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   clock=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));duration=Fraction(round(v['seconds']*50),50)
   a=Fraction(clock['start_cycles'])-epoch*rate;b=Fraction(clock['end_cycles'])-(epoch+duration)*rate
   need(0<=a<=limit and 0<=b<=limit and abs(a-b)<=limit,'Original clocks discontinuous')
  last=-1;fuel=v['configuration']['fuel_kg'];rcs=v['configuration']['rcs']['fuel_kg']
  for row in f['trace']:
   x=row['vehicle'];need(row['seconds']>last,'Nonmonotone trace');last=row['seconds']
   need(0<=x['fuel_kg']<=fuel and 0<=x['rcs']['fuel_kg']<=rcs,'Inventory refill');fuel=x['fuel_kg'];rcs=x['rcs']['fuel_kg']
   need(x['flight_services']['guidance_power_available'],'Guidance power lost')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
