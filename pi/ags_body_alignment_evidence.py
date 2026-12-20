"""Independent original body-frame alignment and navigation-guard audit."""
import math
from fractions import Fraction
from ags_gyro_calibration_evidence import assess as gyro_assess
from ags_control_return_evidence import assess as return_assess
from ags_gyro_physics import check as physics

def assess_body(f):
 failures=[]
 def need(ok,msg):
  if not ok and msg not in failures:failures.append(msg)
 try:
  c=f['flight_continuation'];g=c['body_alignment'];prior=g['before'];seq=g['sequence_before'];end=c['prefix']['return_control']['control_handoff']
  need(prior==end['after'] and seq==end['sequence_after'],'Body alignment replaced preceding flight endpoint')
  need(len(g['rows'])==1020,'Incomplete body alignment sequence');entered=None;aligned=0
  for row in g['rows']:
   a=row['before'];b=row['after'];seq+=1
   need({k:v for k,v in a.items() if k!='atca'}=={k:v for k,v in prior.items() if k!='atca'} and row['sequence']==seq and abs(b['seconds']-a['seconds']-.02)<1e-8,'Body alignment step discontinuity')
   need(row['input30']&4 and not row['input30']&0o1000 and row['input31']==0o77777,'Unsafe body alignment authority')
   need(row['input32']==g['inhibited_channel32'] and all(not row['input32']&(1<<(bit-1)) for bit in g['crew_disable_bits']),'Body alignment jet isolation missing')
   physics(a,b,row,g['jets'],need)
   need(not b['engine'] and b['force']==[0,0,0] and b['torque']==[0,0,0],'Body alignment applied propulsion')
   for key in ('mass','fuel','rcs_fuel','rate','stage_events'):need(b[key]==g['before'][key],'Body alignment changed coast/inventory')
   for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):need(0<=Fraction(row['original_cycles'][name])-Fraction(seq-1,50)*hz<=slack,'Body alignment original clock differs')
   mode=row['original']['mode'];need(mode in (0,81920),'Unexpected body alignment mode')
   if mode==81920:
    if entered is None:entered=b['seconds']
    if b['seconds']-entered>=.04-1e-8:
     need(row['original']['matrix_words']==[65536,0,0,0,65536,0,0,0,65536],'Original body-axis matrix differs from identity')
     need(row['original']['ports'][16]&0o3000==0o2000,'Original alignment engine-off contacts differ')
   if row['phase']=='aligned':aligned+=1;need(mode==81920,'Body-axis alignment not maintained')
   need(row['original']['gyro_words']==c['prefix']['gyro_calibration']['original_after']['gyro_words'],'Body alignment lost gyro compensation')
   prior=b
  need(prior==g['after'] and seq==g['sequence_after'] and g['original_after']==g['rows'][-1]['original'],'Body alignment endpoint differs')
  need(aligned==500 and g['original_after']['mode']==0,'Incomplete body alignment dwell/exit')
  need(g['guard']['rejected'] is True and g['guard']['unchanged'] is True and g['guard']['proof']['ags_mode']==81920,'Incompatible body-reference navigation not blocked')
  failures.extend(return_assess(f,c['return_control'],g,g['original_after']['gyro_words'])['failures'])
 except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError) as exc:failures.append(str(exc))
 return dict(passed=not failures,failures=failures)


def assess(f):
 """Full chain: accepted gyro behavior plus the subsequent body-frame segment."""
 failures=[]
 try:
  prefix=dict(f);prefix['flight_continuation']=f['flight_continuation']['prefix'];failures.extend(gyro_assess(prefix)['failures'])
 except (KeyError,TypeError,ValueError) as exc:failures.append(str(exc))
 failures.extend(assess_body(f)['failures'])
 return dict(passed=not failures,failures=failures)
