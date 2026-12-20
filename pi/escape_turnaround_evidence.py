"""Independent state/chronology audit of the declared engineering escape gate."""
import math
from escape_recovery_evidence import linear_conservation

def assess(plant,expect_release=True,expect_qualification=True):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 try:
  escape=plant['escape'];j=escape['tower_jettison'];q=j['simulated_crew_qualification'];c=q['configuration'];rows=q['observations'];need(bool(rows),'Missing turnaround observations')
  need(c==escape['configuration']['tower_jettison']['simulated_crew_qualification'],'Qualification limits differ from configured crew policy')
  last=None;stable=None;first=None;saw_forward=False
  for row in rows:
   t=row['seconds'];att=row['body_to_inertial'];v=row['air_velocity_m_s'];w=row['body_rate_rad_s']
   need(all(type(x) in (int,float) and math.isfinite(x) for x in [t,*att,*v,*w]),'Nonfinite physical observation')
   need(last is None or t>last,'Nonmonotone observation time');need(abs(sum(x*x for x in att)-1)<1e-10,'Invalid attitude norm')
   qw,qx,qy,qz=att;axis=[-(1-2*(qy*qy+qz*qz)),-2*(qx*qy+qw*qz),-2*(qx*qz-qw*qy)]
   speed=math.sqrt(sum(x*x for x in v));rate=math.sqrt(sum(x*x for x in w));angle=math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(axis,v))/speed)))) if speed else None
   saw_forward |= angle is not None and angle>90
   need(abs(speed-row['airspeed_m_s'])<1e-9 and abs(rate-row['rate_rad_s'])<1e-9 and (angle is None and row['angle_deg'] is None or angle is not None and abs(angle-row['angle_deg'])<1e-7),'Derived geometry differs')
   good=row['burnout'] is True and row['canard_deployed'] is True and speed>=c['minimum_airspeed_m_s'] and angle is not None and angle<=c['maximum_angle_deg'] and rate<=c['maximum_rate_rad_s']
   if not good:stable=None
   elif stable is None or last is not None and t-last>.020000001:stable=t
   ready=good and t-stable+1e-12>=c['hold_s'];need(row['stable_since_s']==stable and row['qualified']==ready,'Incorrect continuous dwell')
   if ready and first is None:first=t
   last=t
  need(saw_forward,'No initial forward attitude; turnaround not demonstrated')
  need((first is not None)==expect_qualification and q['qualified_at']==first,'Wrong qualification outcome')
  requests=[e for e in j['events'] if e['event']=='abort_tower_jettison_requested']
  need(len(requests)==int(expect_qualification),'Wrong number of crew requests')
  if requests:need(requests[0]['seconds']==first and requests[0]['origin']=='simulated_crew','Crew command not at qualified state')
  need(j['released']==expect_release,'Wrong physical tower release outcome')
  if expect_release:
   record=j['record'];need(record is not None and first is not None and record['seconds']>first,'Missing later physical separation')
   if record is not None:
    fired=[x['fired_at'] for x in j['power']['channels'].values() if x['fired_at'] is not None];need(bool(fired) and abs(record['seconds']-min(fired))<1e-8,'Separation bypassed powered firing delay')
    need(linear_conservation(record),'Separation linear momentum differs from physical bodies')
    key='angular_momentum_about_original_com'
    need(all(type(x) in (int,float) and math.isfinite(x) for x in record[key+'_before']+record[key+'_after']) and len(record[key+'_before'])==len(record[key+'_after'])==3 and math.dist(record[key+'_before'],record[key+'_after'])<1e-7,'Separation angular momentum discontinuity')
    need(escape['canard']['attachment']=='ESCAPE_TOWER','Canards did not depart with actual tower')
    need(any(b['name']=='CM_ABORT' for b in plant['released_bodies']) and any(b['name']=='ESCAPE_TOWER' for b in plant['released_bodies']),'Separated physical bodies missing')
  else:need(j['record'] is None and not any(b['name']=='CM_ABORT' for b in plant['released_bodies']),'Inhibited release fabricated a CM body')
  need(escape['released'] and len([e for e in escape['events'] if e['event']=='cm_tower_release'])==1,'Missing unique EDS escape release')
 except (KeyError,ValueError,TypeError,IndexError,ZeroDivisionError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,historical_trajectory_validated=False,mission_scale_calibrated=False)
