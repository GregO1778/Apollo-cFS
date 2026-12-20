"""Independent original V73/K-factor and physical outage recovery audit."""
from fractions import Fraction
from ags_physical_recovery_evidence import assess as physical_assess
CASES={'outage-002':.02,'outage-018':.18,'outage-020':.2,'outage-102':1.02,'outage-300':3.,'outage-798':7.98,'outage-5998':59.98}
def assess(f):
 if f.get('attached_recovery') is True:
  from ags_physical_recovery_evidence import assess_attached
  result=assess_attached(f)
 else:result=physical_assess(f)
 errors=list(result['failures'])
 def need(ok,why):
  if not ok and why not in errors:errors.append(why)
 if errors:return dict(passed=False,failures=errors,hardware_qualification=False)
 try:
  duration=f['outage_duration_s'];ticks=round(duration*50);proof=f['proof'];clock=f['clock'];before=clock['before'];after=clock['after']
  need(clock['passed'] and clock['verb']==73 and clock['committed'] is True and clock['requested_centiseconds']==2*ticks,'Original V73 correction differs from outage')
  def decoded(snapshot):
   return {name:sum((-(word^0o77777) if word&0o40000 else word)*(1<<14)**(len(words)-1-i) for i,word in enumerate(words)) for name,words in snapshot['words'].items()}
  a=decoded(before);b=decoded(after);need(a==before['centiseconds'] and b==after['centiseconds'],'Original clock words do not match decoded values')
  elapsed=Fraction((after['cycles']-before['cycles'])*1200,1024000)
  need(abs(b['clock']-a['clock']-elapsed-2*ticks)<=1,'Independent original clock correction mismatch')
  need(all(a[n]==b[n] for n in ('tephem','LM_epoch','CSM_epoch')),'Clock correction changed unrelated epochs')
  need(after['display']['program']=='00','Clock load did not return to original P00')
  prior=0.
  for h in f['pre_outage'].get('guidance_recovery_history',[]):
   q=h['isolation'];events=[e for e in q['events'] if e['event']=='guidance_supply_switch_on'];need(h['acceptance']['passed'] and len(events)==1,'Invalid prior recovery');prior+=events[0]['seconds']-q['isolated_at_s']
  cumulative=round((prior+duration)*50)/50
  need(abs(f.get('cumulative_outage_s',duration)-cumulative)<1e-8,'Cumulative clock loss inconsistent')
  k=cumulative
  if 'ags_clock_observations' in proof:
   observations=proof['ags_clock_observations'];need(len(observations)==2,'Missing original software clock observations')
   decoded_clock=[]
   for row in observations:
    words=row['words'];need(len(words)==2 and all(type(w) is int and 0<=w<=262143 for w in words),'Invalid software clock words')
    decoded_clock.append((words[0] if words[0]<131072 else words[0]-262144)*2+(words[1]&131071)/65536)
    need(abs(proof['attachment_epoch']+row['physical_seconds']-row['sequence']/50-cumulative)<1e-7,'Software clock observation lacks physical continuity')
   need(99<=observations[1]['sequence']-observations[0]['sequence']<=101 and abs(observations[1]['physical_seconds']-observations[0]['physical_seconds']-2)<=.020001 and abs(decoded_clock[1]-decoded_clock[0]-2)<1e-7,'Software clock progression invalid')
   for row in observations:
    previous=row['prior'];pw=previous['words'];rw=row['words']
    need(previous['sequence']==row['sequence']-1 and abs(row['physical_seconds']-previous['physical_seconds']-.02)<1e-7 and rw[0]==pw[0]+1 and rw[1]==pw[1],'Navigation clock transition lacks preceding original observation')
   measured=proof['attachment_epoch']+observations[1]['physical_seconds']-decoded_clock[1];k=round(measured*50)/50
   need(-59.98<=k<=59.98 and abs(k-measured)<=.010001,'Unrepresentable original software clock offset')
  zero='-00000' if k<0 else '+00000'
  need(proof['ags_k_seconds']==k and proof['k_display']['registers']==[zero,zero,f'{round(k*100):+06d}'],'Original K-factor readback differs from observed clock')
  q=f['before_connect']['guidance_quarantine'];events=[e for e in q['events'] if e['event']=='guidance_supply_switch_on'];need(len(events)==1 and abs(events[0]['seconds']-q['isolated_at_s']-duration)<1e-8,'Supply event clock differs from outage')
  need(proof['sensor_samples']>=50 and proof['transfer']['complete_at']>proof['reset_sequence']/50,'Sensor or navigation evidence not fresh after reset')
  need(f['alignment']['passed'] and abs(f['alignment']['duration_seconds']-2)<=.04,'Original two-second alignment missing')
  current=proof['attachment_epoch']+f['before_connect']['seconds'];need(abs(proof['navigation_epoch']+k-current)<=2.1,'Recovered navigation epoch differs from physical clock')
  need(abs(proof['load_epoch']-proof['attachment_epoch']-f['physical_load']['seconds'])<1e-8,'Loaded state epoch is disconnected from physical state')
 except (KeyError,TypeError,ValueError,IndexError,ZeroDivisionError,OverflowError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
