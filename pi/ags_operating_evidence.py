"""Independent RHC contact, physical-rate and recovered-authority audit."""
from fractions import Fraction
CASES={f'operating-{axis}-{direction}':(index,sign) for index,axis in enumerate(('roll','pitch','yaw')) for direction,sign in (('positive',1),('negative',-1))}
CASES.update({'operating-opposed-contacts':(1,0),'operating-manual-power-recovery':(1,1)})
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok and why not in errors:errors.append(why)
 try:
  axis,direction=CASES[f['case']];power=f['case']=='operating-manual-power-recovery';rows=f['combined_trace'];need(len(rows)==1000 and len(f['feedback_trace'])==1000 and len(f['trace'])==100,'Incomplete operating history')
  edges=[e for e in f['commands'] if e.get('event') in ('manual_rate_takeover','manual_rate_center','manual_rate_release')]
  positive,negative=((5,6),(1,2),(3,4))[axis];driven=0o37777
  for bit in ((positive,negative) if direction==0 else (positive if direction>0 else negative,)):driven &= ~(1<<(bit-1))
  need([(e['seconds'],e['input31']) for e in edges]==[(14,driven),(16,0o37777),(17,0o77777)],'Wrong crew contact sequence')
  hold=[e for e in f['commands'] if e.get('event')=='operating_original_hold_readback'];need(len(hold)==1 and hold[0]['seconds']==17.5 and hold[0]['word']==0,'Original hold readback absent')
  fuel=f['final']['configuration']['fuel_kg'];rcsfuel=f['final']['configuration']['rcs']['fuel_kg'];outage=0
  for i,r in enumerate(rows,1):
   t=r['seconds'];need(abs(t-i*.02)<1e-8,'Physical clock gap');lm=r['lm'];a=r['atca'];q=r['feedback'];manual=14+1e-8<t<=17+1e-8;driving=14+1e-8<t<=16+1e-8;lost=power and 14.4+1e-8<t<=14.8+1e-8;selected=t<=18+1e-8
   need(bool(lm['channel30']&0o1000)==selected,'Wrong authority boundary')
   if t>14+1e-8:need(lm['input31']==(driven if driving else 0o37777 if manual else 0o77777),'Wrong manual/detent contact')
   need(a['configuration']['powered']==(not lost) and not a['configuration']['failed'],'Wrong ATCA power state');outage+=lost
   need(not a['configuration'].get('output_faults') and a['configuration'].get('mode_fault','none')=='none','Hidden actuator fault')
   need(r['guidance_power'],'Actuator outage stopped computer power')
   need(q['mode']==a['configuration']['mode_control'],'False mode indication')
   if t>12+1e-8:need(q['mode']=='attitude_hold','Manual takeover without attitude-hold selection')
   if lost:need(all(j['level']==0 and not j['commanded'] for j in r['rcs']['jets']),'Unpowered manual actuator fired')
   need(q==f['feedback_trace'][i-1] and q['faults'] is None,'Altered receiving trace')
   ch=lm['channel30'];truth={0o40000:not bool(ch&0o1000) or (q['mode']=='attitude_hold' and not lm['input31']&0o40000),0o20000:q['mode']=='auto',0o10000:r['engine_on'] and not q['ascent'],0o4000:r['engine_on'] and q['ascent'],0o2000:not bool(ch&1),0o1000:not bool(ch&0o10)}
   word=q['prior']
   for mask,on in truth.items():word=word&~mask if on else word|mask
   need(word==q['delivered']==q['observed'],'Original receiving contact readback wrong')
   need(all(q['lm'][k]==lm[k] for k in ('channel30','input31')),'Contact source differs')
   if lost or not selected:need(a['jet_words']==[0,0],'Unpowered/disconnected outputs active')
   if t>14:need(not r['engine_on'] and r['aps']['average_thrust_n']==0 and not r['aps']['maintained_on'],'Manual recovery restarted main engine')
   need(0<=r['fuel_kg']<=fuel and 0<=r['rcs']['fuel_kg']<=rcsfuel,'Inventory refill');fuel=r['fuel_kg'];rcsfuel=r['rcs']['fuel_kg']
   if i%10==0:
    v=f['trace'][i//10-1]['vehicle'];need(r['body_rate_rad_s']==v['body_rate_rad_s'] and r['rcs']==v['rcs'] and r['aps']==v['ascent_engine'] and r['atca']==v['ags_atca'],'Vehicle trace differs')
  need(outage==(20 if power else 0),'Missing complete outage')
  driven_rows=[r for r in rows if 15.8<r['seconds']<16.00001]
  for r in driven_rows:
   for j,rate in enumerate(r['body_rate_rad_s']):
    target=.1*direction if j==axis else 0
    need(abs(rate-target)<.025,'Manual rate did not reach signed demand or cancel opposed contacts')
  centered=[r for r in rows if 16.8<r['seconds']<17.00001]
  need(bool(centered) and all(max(abs(x) for x in r['body_rate_rad_s'])<.025 for r in centered),'Centered control did not damp rates')
  end=f['final'];need(len(end['stage_events'])==1 and end['ascent_engine']['burned_kg']>0,'Powered abort missing')
  need(rows[-1]['rcs']==end['rcs'] and rows[-1]['body_rate_rad_s']==end['body_rate_rad_s'],'Endpoint mismatch')
  need(rows[-1]['lm']['channel30']&4 and not rows[-1]['engine_on'] and end['ags_atca']['jet_words']==[0,0],'Unsafe final handback')
  for n,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][n];epoch=Fraction(str(f['attachment_epoch']));start=c['start_cycles']-epoch*rate;stop=c['end_cycles']-(epoch+20)*rate
   need(0<=start<=limit and 0<=stop<=limit and abs(stop-start)<=limit,'Original clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
