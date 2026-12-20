"""Independent analytic check of the declared held-reset bus waveform."""
import math

def assess(f):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 try:
  t=f['voltage_transient'];rows=t['rows'];start=t['start'];v=t['initial_rail']['voltage_v'];ready=t['initial_rail']['ready'];stable=t['initial_rail']['stable_seconds'];events=list(t['initial_rail']['events'])
  c=t['initial_rail']['configuration'];need((c['time_constant_s'],c['dropout_v'],c['recovery_v'],c['stable_s'],c['initial_v'],c['initially_ready'])==(.04,20.,24.,.1,28.,True),'Unexpected transient estimate')
  need(len(rows)==150 and abs(start-f['pre_outage']['seconds'])<1e-8,'Incomplete transient history')
  for i,row in enumerate(rows):
   b=row['before'];s=b['supply'];now=start+i*.02;powered=100<=i<104 or i>=110;voltage=18. if 115<=i<120 else 28.;target=voltage if powered else 0.
   need(abs(b['seconds']-now)<1e-8 and abs(row['seconds']-now-.02)<1e-8,'Transient sample timing')
   need(s['powered']==powered and s['voltage_v']==voltage and not s['failed'] and not s['tripped'],'Bus waveform differs')
   need(abs(b['rail']['voltage_v']-v)<1e-9 and b['rail']['ready']==ready,'Disconnected rail history')
   end=target+(v-target)*math.exp(-.5)
   if ready and end<=20.:
    crossing=now+.04*math.log((v-target)/(20.-target));events.append(dict(seconds=crossing,event='dropout'));ready=False;stable=0.
   if not ready:
    if end<24.:stable=0.
    else:
     above=.02 if v>=24. else .02-.04*math.log((target-v)/(target-24.))
     if stable+above>=.1-1e-12:ready=True;events.append(dict(seconds=now+.02-above+.1-stable,event='power_qualified'))
     stable=min(.1,stable+above)
   actual=row['rail'];need(abs(actual['voltage_v']-end)<1e-9 and actual['ready']==ready and abs(actual['stable_seconds']-stable)<1e-9,'Analytic rail or hysteresis mismatch')
   need(len(actual['events'])==len(events) and all(a['event']==e['event'] and abs(a['seconds']-e['seconds'])<1e-8 for a,e in zip(actual['events'],events)),'Threshold event timing mismatch')
   q=row['quarantine'];need(q['sensor_delivery']=='disconnected' and not q['navigation_valid'] and not q['automatic_restart_permitted'] and not any(e['event']=='guidance_supply_switch_on' for e in q['events']),'Transient released reset or navigation early')
   v=end
  attempts=t['attempts'];need(len(attempts)==6,'Missing unstable restoration attempts')
  for row,index in zip(attempts,(100,104,110,115,120,125)):
   need(abs(row['seconds']-start-index*.02)<1e-8 and row['rejected'] and row['unchanged'] and row['cycles_before']==row['cycles_after']==f['original_before_cycles'],'Unsafe transient restoration')
  need(ready and f['before_connect']['flight_services']['guidance_voltage']['ready'],'Supply did not qualify')
 except (KeyError,ValueError,TypeError,IndexError,ZeroDivisionError,OverflowError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,flight_calibrated=False)
