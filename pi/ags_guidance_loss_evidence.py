"""Independent post-ignition outage/restore-quarantine audit; no restart claim."""
import math
from fractions import Fraction

def coast(y,dt,mu):
 n=math.ceil(dt/.01);h=dt/n;y=list(y)
 def d(q):
  r=math.sqrt(sum(x*x for x in q[:3]));return q[3:]+[-mu*x/r**3 for x in q[:3]]
 for _ in range(n):
  a=d(y);b=d([x+h*k/2 for x,k in zip(y,a)]);c=d([x+h*k/2 for x,k in zip(y,b)]);e=d([x+h*k for x,k in zip(y,c)]);y=[x+h*(aa+2*bb+2*cc+ee)/6 for x,aa,bb,cc,ee in zip(y,a,b,c,e)]
 return y

def assess(f):
 errors=[];comparison=None
 def need(ok,msg):
  if not ok:errors.append(msg)
 try:
  need(f['case']=='guidance-power-loss','Wrong outage case');before=f['before'];end=f['final'];rows=f['coast'];need(len(rows)==15,'Missing physical coast samples')
  need(before['ascent_engine']['average_thrust_n']>0 and len(before['stage_events'])==1,'No original powered ascent before loss')
  need(f['original_before']==f['original_after'] and f['sequence_before']==f['sequence_after'],'Original computer state advanced or reset')
  need(f['sensor_packets_delivered_during_coast']==0,'Sensor delivery across disconnected interface')
  for name,rate,limit in [('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)]:
   excess=Fraction(f['original_before'][name]['cycles'])-Fraction(f['sequence_before'],50)*rate
   need(0<=excess<=limit,'Frozen original clock not at physical isolation boundary')
  need(abs(f['sequence_before']/50-f['attachment_epoch']-before['seconds'])<1e-8,'Original/physical isolation epoch differs')
  need(abs(end['seconds']-before['seconds']-3)<1e-8 and end==rows[-1],'Incomplete physical outage interval')
  last=before['seconds'];fuel=before['fuel_kg'];rcs=before['rcs']['fuel_kg']
  previous=None
  for sample_index,row in enumerate(rows,1):
   t=row['seconds'];q=row['guidance_quarantine'];need(math.isfinite(t) and t>last,'Nonmonotone physical coast');last=t
   need(all(math.isfinite(x) for x in row['position_m']+row['velocity_m_s']),'Nonfinite trajectory')
   need(0<=row['fuel_kg']<=fuel and 0<=row['rcs']['fuel_kg']<=rcs,'Inventory refill');fuel=row['fuel_kg'];rcs=row['rcs']['fuel_kg']
   need(row['ascent_engine']['average_thrust_n']==0 and not row['ascent_engine']['maintained_on'],'Powered thrust during isolated coast')
   need(not q['navigation_valid'] and not q['automatic_restart_permitted'] and q['sensor_delivery']=='disconnected','False restored navigation/control qualification')
   need(row['stage_events']==before['stage_events'],'Stage history changed during outage')
   need(abs(t-before['seconds']-sample_index*.2)<1e-8,'Wrong physical sample epoch')
   if previous is not None:
    prediction=coast(previous['position_m']+previous['velocity_m_s'],t-previous['seconds'],4.9028e12)
    need(math.dist(prediction[:3],row['position_m'])<=.001 and math.dist(prediction[3:],row['velocity_m_s'])<=.00001,'Intermediate coast differs from independent propagation')
   previous=row
   elapsed=t-before['seconds'];need(row['flight_services']['guidance_power_available']==(elapsed>2+1e-8),'Wrong supply restoration epoch')
  events=end['guidance_quarantine']['events'];need(len(events)==2 and events[0]['event']=='guidance_supply_isolated' and events[0]['seconds']==before['seconds'] and events[1]['event']=='guidance_supply_switch_on' and abs(events[1]['seconds']-before['seconds']-2)<1e-8,'Wrong outage/restoration event history')
  first=rows[0];need(f['gravity_mu_m3_s2']==4.9028e12,'Unexpected synthetic gravity fixture');y=coast(first['position_m']+first['velocity_m_s'],end['seconds']-first['seconds'],f['gravity_mu_m3_s2']);pe=math.dist(y[:3],end['position_m']);ve=math.dist(y[3:],end['velocity_m_s']);comparison=dict(position_error_m=pe,velocity_error_m_s=ve,limits=dict(position_m=.001,velocity_m_s=.00001));need(pe<=.001 and ve<=.00001,'Coast differs from independent two-body propagation')
 except (KeyError,TypeError,ValueError,IndexError,ZeroDivisionError,OverflowError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,coast_comparison=comparison,automatic_restart_qualified=False,historical_trajectory_validated=False)
