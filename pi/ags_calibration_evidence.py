"""Independent physical and original FP8 accelerometer calibration audit."""
import math
from fractions import Fraction
from ags_acquisition_evidence import rotate
from cold_navigation_reference import transform
from cold_powered_evidence import assess as powered_assess
from ags_acquisition_evidence import rk4

def assess(f):
 errors=[]
 def need(ok,message):
  if not ok and message not in errors:errors.append(message)
 def signed(x):return x-262144 if x&131072 else x
 try:
  flight=f['flight_continuation'];prefix=dict(f);prefix['flight_continuation']=flight['powered'];errors.extend(powered_assess(prefix)['failures'])
  c=flight['calibration'];prior=c['before'];start=prior;seq=c['sequence_before'];bias=c['injected_bias_m_s2'];entry=None;corrected=None;exit_time=None;expected=[-b*.02/.3048*65536 for b in bias]
  need(len(bias)==3 and all(math.isfinite(b) and abs(b)<=.02 for b in bias) and any(b!=0 for b in bias),'Invalid injected calibration bias')
  if c['case'].startswith('apollo17-'):
   # Independently read the reported unit values, rather than importing the
   # generator's injected vector. The source PDF identity is mandatory.
   import hashlib,json
   from pathlib import Path
   root=Path(__file__).parent/'references';data=json.loads((root/'apollo17-sensor-calibration.json').read_text())
   phases={'apollo17-flight-load':'flight_load','apollo17-system-activation':'system_activation','apollo17-post-ascent':'post_ascent','apollo17-post-docking':'post_docking'}
   phase=phases[c['case']];reported=data['ags'][phase]['bias_micro_g']
   expected_bias=[float(Fraction(str(x))*Fraction(980665,100000000000)) for x in reported]
   need(max(abs(x-y) for x,y in zip(bias,expected_bias))<1e-15,'Reported Apollo 17 bias differs')
   source=c['source_provenance'];need(source['source_sha256']==data['source_sha256']==hashlib.sha256((root/data['source_file']).read_bytes()).hexdigest(),'Apollo 17 calibration source identity differs')
   need(source['ags_phase']==phase and source['full_mission_validated'] is False,'Reported calibration phase or scope differs')
  for k in ('seconds','position','velocity','attitude','rate','mass','fuel','rcs_fuel','stage_events'):need(prior[k]==flight['powered']['after'][k],'Calibration disconnected from powered endpoint')
  need(len(c['samples'])==len(c['rows'])//50,'Missing calibration attitude observations')
  for row in c['rows']:
   a=row['before'];b=row['after'];dt=b['seconds']-a['seconds'];seq+=1
   need(a==prior and row['sequence']==seq and abs(dt-.02)<1e-8,'Calibration step discontinuity')
   need(row['input30']&4 and not row['input30']&0o1000 and row['input31']==0o77777,'Unsafe calibration crew mode')
   need(row['input32']==c['inhibited_channel32'] and all(not row['input32']&(1<<(bit-1)) for bit in c['crew_disable_bits']),'Calibration jets not isolated')
   need(not b['engine'] and b['force']==[0,0,0] and b['torque']==[0,0,0],'Calibration applied propulsion')
   for k in ('fuel','rcs_fuel','mass','stage_events'):need(b[k]==start[k],'Calibration changed vehicle inventory')
   need(b['rate']==a['rate'],'Calibration changed physical angular rate')
   def rotation(y,t):
    w,x,yq,z=y;wx,wy,wz=a['rate'];return [-(x*wx+yq*wy+z*wz)/2,(w*wx+yq*wz-z*wy)/2,(w*wy+z*wx-x*wz)/2,(w*wz+x*wy-yq*wx)/2]
   attitude=rk4(a['attitude'],dt,rotation);norm=math.hypot(*attitude);attitude=[x/norm for x in attitude]
   need(math.dist(attitude,b['attitude'])<1e-9,'Calibration physical rotation differs')

   def dynamics(y,t):
    radius=math.hypot(*y[:3]);return y[3:]+[-4.9028e12*x/radius**3 for x in y[:3]]
   end=rk4(a['position']+a['velocity'],dt,dynamics)
   need(math.dist(end[:3],b['position'])<.001 and math.dist(end[3:],b['velocity'])<1e-5,'Calibration coast dynamics differ')
   elapsed=b['seconds']-start['seconds']
   need(all(abs(v-u-elapsed*(32000+d/(.003125*.3048)))<1.001 for u,v,d in zip(start['asa_total'],b['asa_total'],bias)),'ASA pulse ledger differs from injected bias')
   for name,hz,slack in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
    gap=Fraction(row['original_cycles'][name])-Fraction(row['sequence']-1,50)*hz;need(0<=gap<=slack,'Calibration original clock differs')
   mode=row['mode'];need(mode in (0,114688),'Unexpected original calibration mode')
   if mode==114688 and entry is None:entry=b['seconds']
   if entry is not None and mode==0 and exit_time is None:exit_time=b['seconds']
   good=all(abs(signed(w)-e)<=2 for w,e in zip(row['bias_words'],expected))
   if good and corrected is None:corrected=b['seconds']
   if corrected is not None:need(good,'Calibration correction not retained')
   prior=b
  need(prior==c['after'] and seq==c['sequence_after'],'Calibration endpoint mismatch')
  need(entry is not None and corrected is not None and 30-1e-6<=corrected-entry<=34+1e-6,'Calibration correction timing differs')
  need(entry is not None and exit_time is not None and 300-1e-6<=exit_time-entry<=304+1e-6,'Calibration automatic return timing differs')
  need(c['original_after']['mode']==0,'Calibration did not return to inertial mode')
  for i,sample in enumerate(c['samples']):
   row=c['rows'][(i+1)*50-1];need(sample['sequence']==row['sequence'] and sample['physical']==row['after'],'Calibration attitude observation disconnected')
   need(sample['original']['gyro_words']==c['original_before']['gyro_words'],'Accelerometer calibration changed gyro compensation')
   vectors=[rotate(sample['physical']['attitude'],v) for v in ([1,0,0],[0,1,0],[0,0,1])]
   expected_matrix=[x for v in vectors for x in transform(f['cold_alignment'],v+[0,0,0])[:3]]
   actual=[signed(x)/65536 for x in sample['original']['matrix_words']]
   need(len(actual)==9 and max(abs(x-y) for x,y in zip(expected_matrix,actual))<=.001,'Original calibration attitude differs from physical frame')
  need(c['original_after']['gyro_words']==c['original_before']['gyro_words'],'Final gyro compensation changed')
  need(c['requires_navigation_refresh'] is True and c['physical_calibration'] is False,'Calibration qualification scope overstated')
 except (KeyError,TypeError,ValueError,IndexError,OverflowError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors)
