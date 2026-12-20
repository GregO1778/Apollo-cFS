"""Independent sustained-fault/repair/clock audit over all retained recoveries."""
from itertools import combinations
from ags_sensor_recovery_evidence import assess as recovery_assess

def assess(flight):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  names=('failed','tripped','undervoltage','overcurrent');expected=[tuple(c) for n in range(1,5) for c in combinations(names,n)]
  rows=flight['recoveries'];need(len(rows)==15,'Incomplete fault-combination sequence')
  need([tuple(f['supply_fault_episode']['kinds']) for f in rows]==expected,'Incorrect combination sequence')
  prior=None
  for index,f in enumerate(rows):
   audit=recovery_assess(f);errors.extend(f'{index}: {e}' for e in audit['failures'])
   if prior is not None:need(f['pre_outage']==prior['final'],'Vehicle replaced between fault episodes')
   dialogue=f['v47_dialogue'];need(len(dialogue)==1,'Unexpected recovery dialogue count')
   d=dialogue[0];need(d['prompt']['passed'] and d['prompt']['prompt']['verb']=='06' and d['prompt']['prompt']['noun']=='16','V47 data entry lacked original prompt')
   need(0<=d['transfer_completed_sequence']-d['transfer_started_sequence']<=3000 and d['acknowledged_sequence']>d['transfer_completed_sequence'] and f['transfer']['data_consumed'],'Transfer was not completed before acknowledgement')
   need(d['clock_readback']['registers']==f['proof']['k_display']['registers'] and d['completion_prompt']['verb']=='50' and d['completion_prompt']['noun']=='16' and d['acknowledged_sequence']>d['prompt']['sequence'],'V47 completion not acknowledged')
   prior=f;episode=f['supply_fault_episode'];kinds=episode['kinds'];attempts=episode['attempts'];start=f['pre_outage']['seconds'];settings=f['pre_outage']['flight_services']['configuration']
   need(f['outage_duration_s']==3 and abs(f['cumulative_outage_s']-3*(index+1))<1e-8,'Outage clock accumulation incorrect')
   need(len(attempts)==16,'Missing sustained restoration attempts')
   fields={dict(failed='failed',tripped='tripped',undervoltage='voltage_v',overcurrent='overcurrent_a')[k] for k in kinds}
   need(set(episode['restored_fields'])==fields,'Repair changed unrelated fields')
   for key,value in episode['post_repair'].items():
    need(value==(episode['before'][key] if key in fields else episode['pre_repair'][key]),'Repair replaced supply state or inventory')
   def fault_present(s):
    return all({'failed':s['failed'] is True,'tripped':s['tripped'] is True,'undervoltage':s['voltage_v']<settings['minimum_voltage_v'],'overcurrent':s['overcurrent_a']<settings['load_a']}[k] for k in kinds)
   need(fault_present(episode['injected']) and fault_present(episode['pre_repair']),'Declared fault not persistent')
   for i,attempt in enumerate(attempts):
    need(abs(attempt['seconds']-start-i*.2)<1e-8,'Restoration attempt off physical schedule')
    need(attempt['rejected'] is True and attempt['unchanged'] is True and attempt['cycles_before']==attempt['cycles_after']==f['original_before_cycles'],'Unsafe restoration advanced plant or original clocks')
    need(fault_present(attempt['supply']) and attempt['supply']['powered'] is False,'Fault prematurely cleared or supply closed')
    need(not any(e['event']=='guidance_supply_switch_on' for e in attempt['events']),'Failed restoration changed outage clock anchor')
   for sample in f['outage']:need(fault_present(sample['flight_services']['supplies']['ascent']),'Coast sample lost persistent fault')
   events=[e for e in f['before_connect']['guidance_quarantine']['events'] if e['event']=='guidance_supply_switch_on']
   need(len(events)==1 and events[0]['available'] is True and abs(events[0]['seconds']-start-3)<1e-8,'Successful restoration timestamp incorrect')
  need(flight['passed'] is True,'Flight reports failure')
 except (KeyError,ValueError,TypeError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,recoveries=15,restoration_rejections=240,hardware_qualification=False)
