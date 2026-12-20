"""Independent clock and ballistic/impulse reconstruction of attached outages."""
import math
from fractions import Fraction
from ags_attached_outage import assess as basic
from ags_guidance_loss_evidence import coast
from reference_frames import rotate

def assess(report):
 result=basic(report);errors=list(result['failures'])
 def need(ok,message):
  if not ok and message not in errors:errors.append(message)
 if errors:return result
 try:
  for case in report['cases']:
   for n,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
    offset=case['computers_before'][n]['cycles']-Fraction(str(report['attachment_epoch']))*rate
    need(0<=offset<=limit,'Original clock not at declared attachment epoch')
   previous=case['initial'];cfg=previous['configuration'];mass=cfg['dry_mass_kg']+cfg['fuel_kg']+cfg['rcs']['fuel_kg']
   for row in case['trace']:
    y=previous['position_m']+previous['velocity_m_s'];a=previous['seconds'];b=row['seconds']
    if len(row['stage_events'])>len(previous['stage_events']):
     event=row['stage_events'][-1];t=event['seconds'];need(a<=t<=b,'Release outside physical interval')
     y=coast(y,t-a,4.9028e12);dv=rotate(previous['body_to_inertial'],[x/mass for x in cfg['attached_stage']['separation_impulse_body_n_s']]);y[3:]=[x+v for x,v in zip(y[3:],dv)];a=t
     need(abs(event['retained_mass_kg']-mass)<1e-8,'Release mass differs from finite inventory')
    y=coast(y,b-a,4.9028e12)
    need(math.dist(y[:3],row['position_m'])<.001 and math.dist(y[3:],row['velocity_m_s'])<.00001,'Independent outage coast or release impulse differs')
    need(row['rcs']['fuel_kg']==previous['rcs']['fuel_kg'] and all(j['level']==0 for j in row['rcs']['jets']),'Isolated attitude jets consumed propellant')
    previous=row
 except (KeyError,TypeError,ValueError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors)
