"""Independent gyro calibration, physical damping and navigation-return audit."""
import math
from fractions import Fraction
from ags_calibrated_handoff_evidence import assess as prefix_assess
from ags_control_return_evidence import assess as return_assess
from ags_gyro_physics import check as physics
from ags_acquisition_evidence import rotate
from cold_navigation_reference import transform

def assess(f):
 failures=[]
 def need(ok,msg):
  if not ok and msg not in failures:failures.append(msg)
 def signed(w):return w-262144 if w&131072 else w
 def continuous(a,b):
  need({k:v for k,v in a.items() if k!='atca'}=={k:v for k,v in b.items() if k!='atca'},'Gyro detailed step continuity differs')
 def same(a,b):
  for k in ('seconds','position','velocity','attitude','rate','mass','fuel','rcs_fuel','stage_events'):need(a[k]==b[k],'Gyro physical endpoint continuity differs')
 try:
  c=f['flight_continuation'];p=dict(f);p['flight_continuation']=c['prefix'];failures.extend(prefix_assess(p)['failures']);d=c['damping'];g=c['gyro_calibration'];same(d['before'],c['prefix']['control_handoff']['after']);prior=d['before']
  need(d['sequence_before']==c['prefix']['control_handoff']['sequence_after'],'Damping scheduler origin changed')
  need(len(d['microsteps'])==5000 and len(d['rows'])==500,'Incomplete physical damping')
  need(d['estimated_deadband_rad_s']==.0005 and d['estimated_minimum_hold_s']==.014,'Changed damping estimates')
  for i,row in enumerate(d['microsteps']):
   a=row['before'];b=row['after'];continuous(a,prior);need(abs(b['seconds']-a['seconds']-.002)<1e-8 and row['index']==i%10 and row['sequence']==d['sequence_before']+i//10,'Damping physical/computer clock discontinuity')
   need(row['input30']&0o1000 and row['input30']&4 and row['input31']==0o37777 and not b['engine'],'Unsafe damping authority')
   need(math.dist(b['atca']['rate_demands_rad_s'],[-x for x in a['rate']])<1e-12,'Manual damping rate feedback differs')
   need(b['atca']['configuration']['minimum_hold_s']==.014 and b['atca']['configuration']['rate_deadband_rad_s']==.0005,'Damping hardware estimate changed')
   physics(a,b,row,d['jets'],need)
   for name,key in (('asa','asa_total'),('asa_gyro','gyro_total')):need(row['signal'][name]==[y-x for x,y in zip(a[key],b[key])],'Damping pulse ledger differs')
   prior=b
  for i,row in enumerate(d['rows']):
   continuous(row['before'],d['microsteps'][i*10]['before']);continuous(row['after'],d['microsteps'][i*10+9]['after']);need(row['sequence']==d['sequence_before']+i+1 and row['original']['mode']==0,'Damping macrostep/original mode differs')
   for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):need(0<=Fraction(row['original_cycles'][name])-Fraction(row['sequence']-1,50)*hz<=slack,'Damping original execution clock differs')
  continuous(prior,d['after']);same(g['before'],d['after']);need(d['sequence_after']==d['sequence_before']+500 and g['sequence_before']==d['sequence_after'],'Damping endpoint scheduler differs')
  need(max(map(abs,g['before']['rate']))<=math.radians(.1),'Gyro rate precondition exceeded')
  prior=g['before'];seq=g['sequence_before'];transitions=[];previous_mode=None;bias=g['injected_bias_rad_s'];declared_case=g.get('case','synthetic')
  if declared_case=='synthetic':need(bias==[1e-5,-1.5e-5,2e-5],'Changed declared gyro bias')
  else:
   import json,hashlib
   from pathlib import Path
   root=Path(__file__).parent/'references';data=json.loads((root/'apollo17-sensor-calibration.json').read_text());phase=declared_case.removeprefix('apollo17-').replace('-','_')
   need(declared_case.startswith('apollo17-') and phase in ('flight_load','system_activation','post_landing','pre_lift_off','post_docking'),'Unknown reported gyro phase')
   expected=[math.radians(x)/3600 for x in data['ags'][phase]['gyro_drift_deg_hr']]
   need(len(bias)==3 and all(math.isfinite(x) for x in bias) and max(abs(x-y) for x,y in zip(bias,expected))<1e-18,'Reported gyro drift differs')
   provenance=g['source_provenance'];need(provenance['source_sha256']==data['source_sha256']==hashlib.sha256((root/data['source_file']).read_bytes()).hexdigest(),'Reported gyro source identity differs')
   need(provenance['ags_phase']==phase and provenance['full_mission_validated'] is False,'Reported gyro scope differs')
  for row in g['rows']:
   a=row['before'];b=row['after'];seq+=1;continuous(a,prior);need(row['sequence']==seq and abs(b['seconds']-a['seconds']-.02)<1e-8,'Calibration clock discontinuity')
   need(row['phase']=='calibration' and row['input30']&4 and not row['input30']&0o1000 and row['input31']==0o77777,'Unsafe gyro calibration authority')
   need(row['input32']==g['inhibited_channel32'] and all(not row['input32']&(1<<(bit-1)) for bit in g['crew_disable_bits']),'Gyro calibration jets not isolated')
   physics(a,b,row,d['jets'],need)
   need(not b['engine'] and b['force']==[0,0,0] and b['torque']==[0,0,0] and b['rate']==g['before']['rate'],'Gyro calibration not free fall')
   for key in ('mass','fuel','rcs_fuel','stage_events'):need(b[key]==g['before'][key],'Calibration inventory changed')
   elapsed=b['seconds']-g['before']['seconds'];need(all(abs(v-u-elapsed*(32000+(r+e)*65536))<1.001 for u,v,r,e in zip(g['before']['gyro_total'],b['gyro_total'],b['rate'],bias)),'Gyro pulses differ from physical bias/rate')
   for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):need(0<=Fraction(row['original_cycles'][name])-Fraction(seq-1,50)*hz<=slack,'Gyro original execution clock differs')
   need(all(abs(v-u-elapsed*(32000+e/(.003125*.3048)))<1.001 for u,v,e in zip(g['before']['asa_total'],b['asa_total'],[.02,-.015,.01])),'Accelerometer pulse ledger changed during gyro calibration')
   need(all(type(w) is int and 0<=w<262144 for w in row['original']['gyro_words']),'Invalid original gyro correction word')
   mode=row['original']['mode']
   if mode!=previous_mode:transitions.append((mode,b['seconds']));previous_mode=mode
   prior=b
  continuous(prior,g['after']);need(seq==g['sequence_after'],'Gyro endpoint scheduler differs')
  need(len(g['rows'])==15610 and g['original_after']==g['rows'][-1]['original'],'Incomplete gyro duration/final observation')
  need([m for m,t in transitions]==[0,49152,98304,0],'Original gyro calibration mode sequence differs')
  if len(transitions)==4:
   need(abs(transitions[2][1]-transitions[1][1]-2)<.021,'Initial IMU alignment duration differs')
   need(298-1e-6<=transitions[3][1]-transitions[2][1]<=302+1e-6,'Gyro automatic return timing differs')
  residual=[b+signed(w)/(2**30*.02) for b,w in zip(bias,g['original_after']['gyro_words'])];need(max(map(abs,residual))<=2e-6,'Gyro compensation residual exceeds predeclared bound')
  need(all(abs(signed(w)+b*.02/.3048*65536)<=2 for w,b in zip(g['original_after']['bias_words'],[.02,-.015,.01])),'Accelerometer compensation lost during gyro calibration')
  need(g['original_after']['mode']==0 and g['requires_navigation_refresh'] is True and g['physical_calibration'] is False,'Gyro qualification scope/mode differs')
  need(len(g['samples'])==len(g['rows'])//50,'Missing gyro attitude observations')
  for i,sample in enumerate(g['samples']):
   row=g['rows'][(i+1)*50-1];need(sample['physical']==row['after'] and sample['original']==row['original'] and sample['sequence']==row['sequence'],'Gyro attitude observation disconnected')
   vectors=[rotate(sample['physical']['attitude'],v) for v in ([1,0,0],[0,1,0],[0,0,1])];expected=[x for v in vectors for x in transform(f['cold_alignment'],v+[0,0,0])[:3]];actual=[signed(w)/65536 for w in sample['original']['matrix_words']]
   need(len(actual)==9 and max(abs(x-y) for x,y in zip(actual,expected))<=.001,'Calibrated original attitude differs from physical frame')
  failures.extend(return_assess(f,c['return_control'],g,g['original_after']['gyro_words'])['failures'])
 except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError) as exc:failures.append(str(exc))
 return dict(passed=not failures,failures=failures)
