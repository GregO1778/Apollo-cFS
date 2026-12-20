"""Fail-closed gate for the explicit retained-platform engineering recovery model."""
import math
from guidance_outage_clock import retained_offset
from guidance_sensor_recovery import qualified
from guidance_hardware_contacts import healthy
from reference_frames import rotate,inverse,multiply,gimbal_angles

def propagate(y,dt,mu):
 n=max(1,math.ceil(abs(dt)/.01));h=dt/n;y=list(y)
 def d(q):
  r=math.hypot(*q[:3]);return q[3:]+[-mu*x/r**3 for x in q[:3]]
 for _ in range(n):
  a=d(y);b=d([x+h*k/2 for x,k in zip(y,a)]);c=d([x+h*k/2 for x,k in zip(y,b)]);e=d([x+h*k for x,k in zip(y,c)]);y=[x+h*(aa+2*bb+2*cc+ee)/6 for x,aa,bb,cc,ee in zip(y,a,b,c,e)]
 return y

def assess(plant,proof):
 errors=[];detail={}
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  q=getattr(plant,'guidance_quarantine',None)
  cold=bool(q and q.get('core_loss'))
  if cold:
   from cold_navigation_qualification import assess as cold_assess
   qualified_cold=cold_assess(plant,proof)
   if not qualified_cold['passed']:return dict(passed=False,failures=['Cold-core loss requires explicit reinitialization']+qualified_cold['failures'],hardware_qualification=False)
  need(q is not None and q['sensor_delivery']=='reacquiring','No sensor reacquisition in progress')
  need(plant.flight_services.power_available and not plant.flight_services.power_interrupted,'Supply unavailable')
  need(plant.flight_services.can_sustain_guidance(.02),'Supply cannot sustain next control interval')
  need(plant.ags_atca is not None and plant.ags_atca.config['powered'] and not plant.ags_atca.config['failed'],'Attitude control unavailable')
  need(plant.ags_atca.mode=='attitude_hold','Manual-rate mode contact unavailable')
  need(healthy(plant.ags_atca.config),'ATCA contact faults require repair before reconnection')
  need(plant.rcs is not None and plant.rcs.enabled and plant.rcs.fuel>0,'Attitude jets unavailable or empty')
  need(abs(proof['seconds']-plant.elapsed)<1e-8,'Stale recovery evidence')
  need(type(proof['sensor_samples']) is int and proof['sensor_samples']>=50,'Insufficient consecutive sensor observations')
  need(qualified(proof.get('sensor_delivery'),plant.elapsed),'Fresh delivery on every sensor path required')
  lm=proof['lm'];need(type(lm['channel32']) is int and lm['channel32']&255==255,'Crew jet isolation must be cleared before reconnection');need(lm['pgns_initialization']['reference_matrix_valid']==1,'Original PGNS reference invalid')
  need(lm['channel30']&0o14==0o14 and not plant.engine,'Crew must release abort and disarm propulsion')
  need(lm['input31']==0o37777 and bool(lm['channel30']&0o1000),'Centered manual control and AGS authority required')
  need(proof['ags_mode']==0,'Original AGS must be in inertial mode')
  need(proof['transfer']['passed'] and proof['transfer']['data_consumed'],'Fresh navigation transfer not consumed')
  need(proof['transfer']['complete_at']>proof['reset_sequence']/50,'Transfer predates reset')
  angles=gimbal_angles(plant.attitude,plant.stable);quantum=2*math.pi/32768
  cdu=lm.get('cdu',lm.get('sensors',{}).get('cdu'));ags=proof['ags_angles'];residual=[]
  for i,angle in enumerate(angles):
   delta=(angle/quantum-cdu[i]+16384)%32768-16384;residual.append(delta)
   need(abs(delta)<=1.01,'Physical CDU orientation not reacquired')
   need(ags[(1,0,2)[i]]==((cdu[i]*4)&0o377774),'AGS/PGNS angle counters disagree')
  need(max(abs(x) for x in plant.rate)<.02,'Physical rates exceed recovery envelope')
  qbody=multiply(inverse(plant.stable),plant.attitude)
  expected=[x for axis in ([1,0,0],[0,1,0],[0,0,1]) for x in rotate(qbody,axis)]
  actual=proof['matrix'];need(len(actual)==9 and all(math.isfinite(x) for x in actual),'Invalid attitude matrix')
  matrix_error=max(abs(x-y) for x,y in zip(actual,expected));need(matrix_error<=.005,'Original AGS attitude differs from physical orientation')
  current_epoch=proof['attachment_epoch']+plant.elapsed
  restorations=[e for e in q['events'] if e['event']=='guidance_supply_switch_on']
  if len(restorations)!=1:return dict(passed=False,failures=errors+['Ambiguous guidance supply restoration history'],hardware_qualification=False)
  restoration=restorations[0]['seconds']
  outage=restoration-q['isolated_at_s']
  prior=retained_offset(getattr(plant,'guidance_recovery_history',[]))
  offset=outage+prior
  clock_offset=offset
  if 'ags_clock_observations' in proof:
   from ags_recovery_clock import correction
   clock_offset=correction(proof['ags_clock_observations'],offset,proof['attachment_epoch'],allow_hours=cold)['seconds']
  need(abs(proof['ags_k_seconds']-clock_offset)<1e-8,'AEA clock-zero correction differs from observed software clock')
  valid_offset=math.isfinite(outage) and outage>=.02-1e-8 and math.isfinite(offset) and .02-1e-8<=offset<=59.98+1e-8
  if not valid_offset:return dict(passed=False,failures=errors+['Outage duration outside qualified clock-entry envelope'],hardware_qualification=False)
  ticks=round(clock_offset*50)
  if abs(offset-round(offset*50)/50)>=1e-8:return dict(passed=False,failures=errors+['Outage is not a physical scheduler boundary'],hardware_qualification=False)
  from ags_recovery_clock import entry
  expected_clock=entry(ticks,allow_hours=cold)['registers']
  need(proof['k_display']['registers']==expected_clock,'Original clock-zero readback unqualified')
  delta=proof['navigation_epoch']+clock_offset-current_epoch
  need(math.isfinite(delta) and abs(delta)<=2.1,'Navigation and physical epochs disagree')
  age=current_epoch-proof['load_epoch'];need(0<=age<=300,'Navigation load outside recovery age limit')
  if not math.isfinite(delta) or abs(delta)>2.1 or not math.isfinite(age) or not 0<=age<=300:
   return dict(passed=False,failures=errors,hardware_qualification=False)
  need(len(proof['navigation_state'])==6,'Invalid navigation vector length')
  y=propagate(plant.position+plant.velocity,delta,plant.mu)
  raw_errors_nav=[a-b for a,b in zip(proof['navigation_state'],y)]
  frame_offset=[0.]*6
  if cold:
   # R47 SCALEVEC emits the freshly observed REFSMMAT frame. The plant
   # retains its pre-outage physical frame. Assess optical error separately;
   # never silently identify these two imperfectly aligned frames.
   from cold_navigation_reference import transform
   projected=transform(proof['cold_navigation']['alignment'],y)
   frame_offset=[b-a for a,b in zip(y,projected)];y=projected
  errors_nav=[a-b for a,b in zip(proof['navigation_state'],y)]
  bounds=[512*.3048+.001*age**2]*3+[.5*.3048+.002*age]*3
  need(len(errors_nav)==6 and all(math.isfinite(e) and abs(e)<=b for e,b in zip(errors_nav,bounds)),'Navigation differs from continuous physical state')
  detail=dict(cdu_residual_counts=residual,matrix_error=matrix_error,navigation_error=errors_nav,navigation_bounds=bounds,navigation_epoch_offset_s=delta)
  if cold:detail.update(physical_navigation_error=raw_errors_nav,observed_reference_frame_offset=frame_offset,navigation_frame='Original cold P51 REFSMMAT; physical alignment assessed separately')
 except (KeyError,TypeError,ValueError,IndexError,AttributeError,ZeroDivisionError,OverflowError) as error:errors.append(str(error))
 return dict(passed=not errors,failures=errors,**detail,hardware_qualification=False)
