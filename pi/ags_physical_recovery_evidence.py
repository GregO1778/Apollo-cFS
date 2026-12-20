"""Independent recorded-trajectory checks for the retained-platform recovery case."""
import math
from fractions import Fraction
from ags_guidance_loss_evidence import coast
from reference_frames import rotate

def assess(result):
 return _assess(result,attached=False)

def assess_attached(result):
 return _assess(result,attached=True)

def _assess(result,*,attached):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 try:
  start=result['pre_outage'];before=result['before_connect'];end=result['final'];off=result['outage'];rows=result['samples']
  need(result['acceptance']['passed'] and result['transfer']['passed'] and result['transfer']['data_consumed'],'Original recovery incomplete')
  cold=result.get('cold_boot_records')
  if cold is not None:
   from cold_boot_qualification import assess as boot_assess
   need(boot_assess(cold)['passed'],'Erased core boot contract failed')
   need(before['guidance_quarantine'].get('cold_initializing') is True,'Cold navigation was not quarantined')
   need(result['load']['companion_state']['passed'],'Cold companion navigation not initialized')
  transient=result.get('voltage_transient')
  if transient is not None:
   from guidance_transient_evidence import assess as transient_assess
   errors.extend(transient_assess(result)['failures'])
  duration=result.get('outage_duration_s',3.)
  if type(duration) not in (int,float) or not math.isfinite(duration) or not .02<=duration<=59.98:return dict(passed=False,failures=['Invalid declared outage'],historical_trajectory_validated=False)
  ticks=round(duration*50);need(abs(duration-ticks/50)<1e-8,'Outage not on physical scheduler boundary')
  sample_times=[k/50 for k in range(10,ticks+1,10)]
  if ticks%10:sample_times.append(ticks/50)
  need(len(off)==len(sample_times) and len(rows)>=100,'Incomplete physical history')
  if attached:
   need(result.get('attached_recovery') is True,'Missing explicit attached recovery declaration')
   need(not start['stage_events'] and start['propulsion_attachment']['connected'] and start['fuel_kg']==start['configuration']['fuel_kg'],'Attached recovery substituted a staged/powered initial state')
   need(before['guidance_quarantine'].get('attached_outage') is True,'Attached outage path not used')
   need(end['propulsion_attachment']['connected'] and not end['stage_events'],'Uncommanded staging during attached recovery')
  else:
   need(len(start['stage_events'])==1 and start['fuel_kg']<start['configuration']['fuel_kg'],'No preceding powered staged flight')
  need(abs(off[-1]['seconds']-start['seconds']-duration)<1e-8,'Incorrect outage duration')
  previous=start
  for i,row in enumerate(off,1):
   need(abs(row['seconds']-start['seconds']-sample_times[i-1])<1e-8,'Missing outage sample')
   prediction=coast(previous['position_m']+previous['velocity_m_s'],row['seconds']-previous['seconds'],4.9028e12)
   need(math.dist(prediction[:3],row['position_m'])<.001 and math.dist(prediction[3:],row['velocity_m_s'])<.00001,'Outage trajectory discontinuity')
   need((not row['flight_services']['guidance_power_available'] or transient is not None or cold is not None) and row['guidance_quarantine']['sensor_delivery']==('cold_core_lost' if cold is not None else 'disconnected'),'Outage interfaces not isolated')
   previous=row
  trajectory=[start]+off+[r['vehicle'] for r in rows]+[before,end]
  trajectory=sorted(trajectory,key=lambda x:x['seconds'])
  fuel=start['fuel_kg'];rcs=start['rcs']['fuel_kg'];last=start
  for row in trajectory:
   need(all(math.isfinite(x) for x in row['position_m']+row['velocity_m_s']+row['body_rate_rad_s']),'Nonfinite physical state')
   need(0<=row['fuel_kg']<=fuel+1e-10 and 0<=row['rcs']['fuel_kg']<=rcs+1e-10,'Physical inventory refill')
   need(row['stage_events']==start['stage_events'],'Staging repeated during recovery')
   need(not row['engine_on'] and row['ascent_engine']['average_thrust_n']==0,'Unsafe engine restart')
   dt=row['seconds']-last['seconds']
   if dt>0 and row['seconds']<=before['seconds']:
    # This fixture has opposing attitude jets and no translation command;
    # independent central-gravity integration catches endpoint substitution.
    prediction=coast(last['position_m']+last['velocity_m_s'],dt,4.9028e12)
    need(math.dist(prediction[:3],row['position_m'])<.001 and math.dist(prediction[3:],row['velocity_m_s'])<.00001,'Recovery trajectory discontinuity')
   fuel=row['fuel_kg'];rcs=row['rcs']['fuel_kg'];last=row
  for name,rate,limit in [('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)]:
   excess=Fraction(result['original_before_cycles'][name])-Fraction(result['sequence_before'],50)*rate
   need(0<=excess<=limit,'Frozen original clock differs from isolation boundary')
  trim=result.get('gimbal_maneuver');trim_ticks=0
  if trim:
   a=trim['before'];b=trim['after'];trim_ticks=round((b['seconds']-a['seconds'])*50)
   need(abs(a['seconds']-before['seconds']-2)<1e-8 and 0<trim_ticks<=750 and abs(trim['seconds']-trim_ticks/50)<1e-8,'Invalid manual maneuver interval')
   def middle(state):
    body_x=rotate(state['body'],[1,0,0]);stable_y=rotate(state['stable'],[0,1,0]);return math.asin(max(-1,min(1,sum(x*y for x,y in zip(body_x,stable_y)))))
   need(abs(middle(a))>.75 and abs(middle(b))<=.62 and max(abs(x) for x in b['rate'])<.003,'Manual maneuver did not preserve sensor margin')
   need(trim['commands'] and trim['commands'][-1]['input31']==0o37777,'Manual controller not centered after maneuver')
  steps=result['control_steps'];need(len(steps)==1600+trim_ticks,'Missing control integration samples')
  if trim:
   need(all(s['crew_input31']==0o37777 for s in steps[:100]) and all(s['crew_input31']==0o77777 for s in steps[100+trim_ticks:]),'Required manual/automatic control segments changed')
   for step in steps[100:100+trim_ticks]:
    word=step['crew_input31'];need(type(word) is int and 0<=word<=0o37777 and word&0o37740==0o37740 and (0o37^ (word&0o37)).bit_count()<=1,'Invalid crew rotation or translation during maneuver')
  last_state=dict(seconds=before['seconds'],position=before['position_m'],velocity=before['velocity_m_s'])
  for step in steps:
   a=step['before'];dt=step['seconds']-a['seconds']
   need(abs(dt-.02)<1e-8 and a['seconds']==last_state['seconds'] and a['position']==last_state['position'] and a['velocity']==last_state['velocity'],'Disconnected control-step history')
   # Midpoint quaternion interpolation, independently integrated force plus gravity.
   sign=1 if sum(x*y for x,y in zip(a['attitude'],step['attitude']))>=0 else -1
   q=[x+sign*y for x,y in zip(a['attitude'],step['attitude'])];norm=math.hypot(*q);q=[x/norm for x in q]
   specific=rotate(q,[x/((a['mass']+step['mass'])/2) for x in step['force_body_n']])
   def derivative(y):
    radius=math.hypot(*y[:3]);return y[3:]+[-4.9028e12*x/radius**3+f for x,f in zip(y[:3],specific)]
   y=a['position']+a['velocity'];k1=derivative(y);k2=derivative([x+dt*k/2 for x,k in zip(y,k1)]);k3=derivative([x+dt*k/2 for x,k in zip(y,k2)]);k4=derivative([x+dt*k for x,k in zip(y,k3)])
   predicted=[x+dt*(u+2*v+2*w+z)/6 for x,u,v,w,z in zip(y,k1,k2,k3,k4)]
   need(math.dist(predicted[:3],step['position'])<.001 and math.dist(predicted[3:],step['velocity'])<.00001,'Powered control trajectory discontinuity')
   need(step['mass']<=a['mass'] and step['mass']>0,'Control-step mass refill')
   last_state=step
  by_time={step['seconds']:step for step in steps}
  for row in trajectory:
   if row['seconds']>before['seconds']:
    step=by_time.get(row['seconds']);need(step is not None and step['position']==row['position_m'] and step['velocity']==row['velocity_m_s'],'Saved trajectory differs from control integration')
  need(last_state['position']==end['position_m'] and last_state['velocity']==end['velocity_m_s'],'Control endpoint differs from continuous integration')
  need('guidance_quarantine' in before and 'guidance_quarantine' not in end,'Controls not deliberately reconnected')
  history=end['guidance_recovery_history'];prior_history=start.get('guidance_recovery_history',[])
  need(len(history)==len(prior_history)+1 and history[:-1]==prior_history and history[-1]['seconds']==before['seconds'],'Incorrect reconnection event')
  need(result['original_before_cycles']==result['original_after_outage_cycles'] and result['sensor_packets_during_outage']==0,'Computer or sensor activity during physical outage')
  need(abs(result['post_reconnection_s']-(32+trim_ticks/50))<1e-8 and abs(end['seconds']-before['seconds']-result['post_reconnection_s'])<1e-8,'Missing post-reconnection flight')
  need(end['ags_atca']['transitions']>before['ags_atca']['transitions'] and end['rcs']['fuel_kg']<before['rcs']['fuel_kg'],'No physical control actuation after reconnection')
  need(max(abs(x) for x in end['body_rate_rad_s'])<.02,'Unsafe post-reconnection rates')
  need(abs(result['sequence_after']/50+result.get('cumulative_outage_s',duration)-result['attachment_epoch']-end['seconds'])<1e-8,'Physical and original clock mapping changed')
 except (KeyError,TypeError,ValueError,IndexError,ZeroDivisionError,OverflowError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,historical_trajectory_validated=False)
