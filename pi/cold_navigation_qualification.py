"""Independent evidence gate for the declared post-erasure navigation procedure."""
import math
from cold_boot_qualification import assess as boot_assess
from agc_state_units import decode_arithmetic
from agc_clock_initialization import signed
from reference_frames import inverse,rotate,gimbal_angles
from lm_star_alignment import STARS

def assess(plant,proof):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  q=plant.guidance_quarantine;c=proof['cold_navigation'];cores=c['cores'];boot=boot_assess(cores)
  need(q['core_loss']==['AGS','LM'] and q['cold_initializing'] is True and boot['passed'] and boot==q['cold_boot'],'Cold boot observations differ from admitted hardware')
  need(proof['lm']['core_lost']==0 and c['ags_core_lost']==0,'Core integrity still unavailable')
  for n,den,slack in (('LM',600,1),('AGS',50,106)):
   need(0<=cores[n]['boot']['cycles']-proof['reset_sequence']*1024000/den<=slack,'Cold boot disconnected from scheduler')
  alignment=c['alignment'];words=cores['LM']['before']['memory'][0o1731:0o1731+18];expected=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
  need(alignment['expected_reference']==expected,'Physical reference replaced after erasure')
  need(proof['reset_sequence']<alignment['start_sequence']<alignment['completed_sequence']<proof['transfer']['complete_at']*50,'Cold alignment/transfer chronology differs')
  need(alignment['reference_words']==proof['lm']['pgns_initialization']['reference_matrix'],'Original aligned reference changed')
  actual=[[decode_arithmetic(alignment['reference_words'][6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
  need(max(abs(actual[i][j]-expected[i][j]) for i in range(3) for j in range(3))<=.001,'Cold reference exceeds optical envelope')
  restorations=[e for e in q['events'] if e['event']=='guidance_supply_switch_on']
  need(len(restorations)==1,'Ambiguous cold power restoration')
  outage=restorations[0]['seconds']-q['isolated_at_s']
  marks=alignment['marks'];need(len(marks)==4,'Two independent two-axis star observations required')
  for row,(number,catalog),axis in zip(marks,(STARS[0],STARS[0],STARS[1],STARS[1]),(0,1,0,1)):
   need(row['entered_degrees']==row[('elevation_degrees','azimuth_degrees')[axis]],'Optical entered angle inconsistent with reticle')
   need(row['star']==number and row['axis']==axis and row['catalog']==list(catalog),'Incorrect original catalog/mark axis')
   vector=[sum(expected[i][j]*catalog[j] for j in range(3)) for i in range(3)];need(vector==row['reference_vector'],'Replaced physical star vector')
   body=rotate(inverse(row['body_to_world']),vector);angle=math.degrees(math.atan2(body[0],body[1]*math.sin(math.radians(row['azimuth_degrees']))+body[2]*math.cos(math.radians(row['azimuth_degrees'])))) if axis==0 else math.degrees(math.atan2(body[1],body[2]))
   need(abs((row['entered_degrees']-angle+180)%360-180)<=.005001,'Optical input differs from actual mark geometry')
   g=gimbal_angles(row['body_to_world'],row['stable_to_world']);quantum=2*math.pi/32768
   need(all(abs((g[i]/quantum-row['cdu'][i]+16384)%32768-16384)<=1.01 for i in range(3)),'Original mark CDU does not track physical orientation')
   need(alignment['start_sequence']<=row['sequence']<alignment['completed_sequence'],'Optical marks outside cold alignment')
   need(abs(proof['attachment_epoch']+row['seconds']-row['sequence']/50-outage)<1e-7,'Optical mark disconnected from physical clock')
  clock=c['clock'];origin=c['clock_origin'];need(clock['before']==origin['clock'] and clock['verb']==73 and clock['committed'] is True,'Missing original cold clock update')
  need(clock['requested_centiseconds']==round((proof['attachment_epoch']+origin['physical_seconds'])*100)-clock['before']['centiseconds']['clock'],'Cold clock correction was not derived from physical time')
  need(abs(clock['after']['centiseconds']['clock']-(proof['attachment_epoch']+origin['after_physical_seconds'])*100)<=1.01,'Original cold clock update did not reach physical epoch')
  now=proof['lm']['pgns_initialization']['clock_words'];current=signed(now[0])*16384+signed(now[1]);need(abs(current-(proof['attachment_epoch']+plant.elapsed)*100)<=1.01,'Original AGC clock is stale after cold initialization')
 except (KeyError,TypeError,ValueError,IndexError,AttributeError,ZeroDivisionError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,physical_optics_calibrated=False)
