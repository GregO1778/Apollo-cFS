"""Independent estimated mode-contact fault acceptance from recorded flight I/O."""
from fractions import Fraction
CASES=('mode-stuck-auto','mode-stuck-attitude-hold')
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  case=f['case'];need(case in CASES,'Unknown mode fault');auto=case=='mode-stuck-auto';rows=f['trace'];end=f['final'];mode='auto' if auto else 'attitude_hold'
  need(len(rows)==100,'Missing twenty-second flight history')
  need(end['ags_atca']['configuration']['mode_fault']==('stuck_'+mode),'Mode fault changed')
  need(end['ags_atca']['configuration']['mode_control']=='attitude_hold','Crew hold not requested')
  need(len(end['stage_events'])==int(auto) and (end['ascent_engine']['burned_kg']>0)==auto,'Incorrect physical staging or ignition')
  if auto:
   disarm=[c for c in f['commands'] if c.get('event')=='crew_disarms_stuck_auto']
   need(len(disarm)==1 and disarm[0]['seconds']>=12-1e-8 and disarm[0]['channel30']&4,'Independent engine disarm missing')
   need(not disarm[0]['ags_ports'][16]&0o2000 and disarm[0]['ags_ports'][16]&0o1000,'Original ignition request not present at disarm')
  fuel=end['configuration']['fuel_kg'];rcs=end['configuration']['rcs']['fuel_kg']
  for i,row in enumerate(rows,1):
   v=row['vehicle'];need(abs(row['seconds']-i*.2)<1e-8,'Wrong flight sample epoch')
   need(v['ags_atca']['effective_mode']==mode,'Mode fault silently repaired')
   need(bool(row['ags_discrete_inputs']&0o20000)==(not auto),'Original FP8 mode contact differs from physical switch')
   need(0<=v['fuel_kg']<=fuel and 0<=v['rcs']['fuel_kg']<=rcs,'Inventory refill');fuel=v['fuel_kg'];rcs=v['rcs']['fuel_kg']
   need(v['flight_services']['guidance_power_available'],'Guidance power interrupted')
   if not auto:need(v['ascent_engine']['average_thrust_n']==0 and not v['stage_events'],'Hold fault permitted thrust/staging')
   if row['seconds']>12.02 and auto:need(v['ascent_engine']['average_thrust_n']==0 and row['lm_channel30']&4,'Disarm failed to remove thrust')
  need(not rows[-1]['lm_channel30']&0o1000,'PGNS handback absent')
  for name,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));a=c['start_cycles']-epoch*rate;b=c['end_cycles']-(epoch+20)*rate
   need(0<=a<=limit and 0<=b<=limit,'Original clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
