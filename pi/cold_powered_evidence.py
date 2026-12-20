"""Independent continuity, force, contact and cutoff audit after cold recovery."""
import math
from fractions import Fraction
from reference_frames import rotate
from cold_recovery_evidence import assess as recovery_assess

PHASES={'nominal-powered':True,'maintained-on-through-open':True,'off-contact-dominates':False,'disarmed-repair':False,'healthy-rearm':True,'hold-inhibits':False,'stuck-auto-disarmed':False,'stuck-auto-ignition':True,'independent-disarm':False,'stuck-hold-inhibits':False,'on-open-inhibits':False,'on-repaired':True,'off-open-maintains':True,'off-open-disarm':False,'disarmed-pgns-return':False}

def assess(f):
 errors=[];details={}
 def need(ok,why):
  if not ok and why not in errors:errors.append(why)
 try:
  errors.extend(recovery_assess(f)['failures']);c=f['flight_continuation'];before=c['before'];end=c['after'];rows=c['rows'];prior=before;previous_seq=c['sequence_before'];seen={};counts={}
  v=f['final'];need(before['seconds']==v['seconds'] and before['position']==v['position_m'] and before['velocity']==v['velocity_m_s'] and before['fuel']==v['fuel_kg'] and before['rcs_fuel']==v['rcs']['fuel_kg'],'Continuation replaced recovery endpoint')
  need(c['attachment_epoch']==f['attachment_epoch'],'Changed physical attachment epoch')
  need(c['sequence_before']==f['sequence_after'],'Continuation reset original scheduler')
  for boundary in ('before','after'):
   for name,rate,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
    excess=Fraction(c['original_'+boundary+'_cycles'][name])-Fraction(c['sequence_'+boundary],50)*rate
    need(0<=excess<=slack,'Original continuation boundary clock mismatch')
  need(c['thrust_n']==v['configuration']['ascent_engine']['thrust_n'] and c['isp_s']==v['configuration']['ascent_engine']['isp_s'] and c['main_direction']==v['configuration']['main_engine_direction_body'],'Changed original vehicle propulsion configuration')
  for row in rows:
   a=row['before'];b=row['after'];dt=b['seconds']-a['seconds'];phase=row['phase'];seen[phase]=b['engine'];counts[phase]=counts.get(phase,0)+1
   physical=lambda v:{k:x for k,x in v.items() if k not in ('mode','mode_request','mode_fault','command_faults')}
   need(physical(a)==physical(prior) and abs(dt-.02)<1e-8 and row['sequence']==previous_seq+1,'Disconnected physical/computer timeline')
   need(phase in set(PHASES)|{'prepare','original-ignition','original-inertial-cutoff'},'Unexpected flight phase')
   for name,rate,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
    excess=Fraction(row['original_before_cycles'][name])-Fraction(previous_seq,50)*rate
    need(0<=excess<=slack,'Original execution clock disconnected from powered step')
   need(a['stage_events']==before['stage_events'] and b['stage_events']==before['stage_events'],'Repeated stage release')
   need(0<=b['fuel']<=a['fuel'] and 0<=b['rcs_fuel']<=a['rcs_fuel'],'Replenished or negative inventory')
   need(abs((a['mass']-b['mass'])-(a['fuel']-b['fuel'])-(a['rcs_fuel']-b['rcs_fuel']))<1e-8,'Unaccounted mass change')
   expected_fault={'on':'stuck_deasserted'} if phase in ('maintained-on-through-open','on-open-inhibits') else {'off':'stuck_asserted'} if phase=='off-contact-dominates' else {'off':'stuck_deasserted'} if phase in ('original-inertial-cutoff','off-open-maintains','off-open-disarm') else {}
   expected_mode_fault='stuck_auto' if phase in ('stuck-auto-disarmed','stuck-auto-ignition','independent-disarm') else 'stuck_attitude_hold' if phase=='stuck-hold-inhibits' else 'none'
   requested='attitude_hold' if phase in ('prepare','hold-inhibits','stuck-auto-disarmed','stuck-auto-ignition','independent-disarm','disarmed-pgns-return') else 'auto'
   need(a['command_faults']==expected_fault and a['mode_fault']==expected_mode_fault and a['mode_request']==requested,'Injected fault or crew switch differs from declared phase')
   if phase in ('off-open-maintains','off-open-disarm'):need(bool(row['output16']&0o2000) and not bool(row['output16']&0o1000),'Original inertial-mode cutoff not observed')
   mode=a['mode_request'] if a['mode_fault']=='none' else a['mode_fault'].removeprefix('stuck_')
   need(a['mode']==mode,'Mode fault silently repaired')
   on=not bool(row['output16']&0o2000);off=not bool(row['output16']&0o1000)
   faults=a['command_faults']
   if 'on' in faults:on=faults['on']=='stuck_asserted'
   if 'off' in faults:off=faults['off']=='stuck_asserted'
   if 'command_contacts' in b['aps']:
    need(b['aps']['command_contacts']==dict(raw_on=not bool(row['output16']&0o2000),raw_off=not bool(row['output16']&0o1000),effective_on=on,effective_off=off,faults=faults),'Repaired command-contact telemetry is stale')
   allowed=bool(row['input30']&0o1000) and not bool(row['input30']&4) and mode=='auto'
   enabled=allowed and not off and (on or a['aps']['maintained_on'])
   expected=c['thrust_n'] if enabled else 0.
   need(b['aps']['average_thrust_n']==expected and b['engine']==enabled,'Physical thrust disagrees with original command/contact gates')
   need(abs(a['fuel']-b['fuel']-expected*dt/(c['isp_s']*9.80665))<1e-8,'Main-engine impulse/fuel ledger differs')
   sign=1 if sum(x*y for x,y in zip(a['attitude'],b['attitude']))>=0 else -1
   q=[x+sign*y for x,y in zip(a['attitude'],b['attitude'])];norm=math.hypot(*q);q=[x/norm for x in q]
   force=[x+expected*y for x,y in zip(b['rcs_force'],c['main_direction'])];specific=rotate(q,[x/((a['mass']+b['mass'])/2) for x in force])
   def derivative(y):
    radius=math.hypot(*y[:3]);return y[3:]+[-4.9028e12*x/radius**3+z for x,z in zip(y[:3],specific)]
   y=a['position']+a['velocity'];k1=derivative(y);k2=derivative([x+dt*k/2 for x,k in zip(y,k1)]);k3=derivative([x+dt*k/2 for x,k in zip(y,k2)]);k4=derivative([x+dt*k for x,k in zip(y,k3)]);prediction=[x+dt*(u+2*v+2*w+z)/6 for x,u,v,w,z in zip(y,k1,k2,k3,k4)]
   need(math.dist(prediction[:3],b['position'])<.001 and math.dist(prediction[3:],b['velocity'])<.00001,'Independent powered trajectory differs')
   prior=b;previous_seq=row['sequence']
  need(prior==end and previous_seq==c['sequence_after'],'Final endpoint not retained')
  need(all(seen.get(k) is v for k,v in PHASES.items()),'Incomplete powered-mode/fault outcomes')
  need(all(counts.get(k)==(25 if k=='nominal-powered' else 100 if k=='disarmed-pgns-return' else 10) for k in PHASES),'Incomplete exposure interval')
  need([e['event'] for e in c['events'] if e['event'] in PHASES]==list(PHASES),'Missing or reordered crew/fault phases')
  need(end['fuel']<before['fuel'] and not end['engine'] and max(abs(x) for x in end['rate'])<.02,'Unsafe final coast')
  from ags_recovery_clock import decode
  from v47_cfs_acceptance import signed18
  from guidance_recovery_gate import propagate
  from cold_navigation_reference import transform
  nav=c['navigation'];proof=f['proof']
  need(all(isinstance(nav[k],list) and len(nav[k])==3 and all(type(x) is int and 0<=x<=0o777777 for x in nav[k]) for k in ('position_words','velocity_words')),'Invalid original navigation words')
  delta=decode(nav['epoch_words'])+proof['ags_k_seconds']-c['attachment_epoch']-end['seconds']
  need(nav['reference_words']==proof['cold_navigation']['alignment']['reference_words'],'Powered flight replaced the aligned reference')
  need(math.isfinite(delta) and -2.1<=delta<=.1,'Powered navigation clock stale')
  if math.isfinite(delta) and -2.1<=delta<=.1:
   # The final two seconds are disarmed coast; use the same observed frame
   # conversion and unchanged navigation/gravity bounds as the recovery gate.
   need(all(not r['after']['engine'] and r['after']['rcs_force']==[0.,0.,0.] for r in rows[-100:]),'Final navigation comparison is not a coast')
   y=transform(proof['cold_navigation']['alignment'],propagate(end['position']+end['velocity'],delta,4.9028e12))
   actual=[signed18(x)*64*.3048 for x in nav['position_words']]+[signed18(x)/16*.3048 for x in nav['velocity_words']]
   age=c['attachment_epoch']+end['seconds']-proof['load_epoch'];need(0<=age<=300,'Powered navigation load too old')
   bounds=[512*.3048+.001*age*age]*3+[.5*.3048+.002*age]*3
   details=dict(navigation_epoch_offset_s=delta,navigation_error=[x-z for x,z in zip(actual,y)],navigation_bounds=bounds,navigation_load_age_s=age)
   need(len(actual)==6 and all(abs(x-z)<=bound for x,z,bound in zip(actual,y,bounds)),'Powered navigation differs from retained physical vehicle')
  need(not rows[-1]['input30']&0o1000 and rows[-1]['input30']&4,'PGNS handback not selected and disarmed')
  need(abs(c['sequence_after']/50+f['cumulative_outage_s']-f['attachment_epoch']-end['seconds'])<1e-8,'Mission clock disconnected')
 except (KeyError,TypeError,ValueError,IndexError,ZeroDivisionError,OverflowError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,qualified_phases=len(PHASES),historical_validation=False,**details)
