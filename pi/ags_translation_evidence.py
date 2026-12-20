"""Independent THC truth, physical jet-impulse/fuel and recovery audit."""
from fractions import Fraction
CASES={f'translation-{axis}-{direction}':(index,sign,False) for index,axis in enumerate(('x','y','z')) for direction,sign in (('positive',1),('negative',-1))}
CASES.update({f'translation-{axis}-opposed':(index,0,False) for index,axis in enumerate(('x','y','z'))})
CASES.update({f'translation-{axis}-power-recovery':(index,1,True) for index,axis in enumerate(('x','y','z'))})
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok and why not in errors:errors.append(why)
 try:
  axis,direction,power=CASES[f['case']];rows=f['combined_trace'];need(len(rows)==1000 and len(f['trace'])==100 and len(f['feedback_trace'])==1000,'Incomplete translation history')
  pos,neg=((7,8),(9,10),(11,12))[axis];driven=0o37777
  for bit in ((pos,neg) if direction==0 else (pos if direction>0 else neg,)):driven &= ~(1<<(bit-1))
  edges=[e for e in f['commands'] if e.get('event') in ('translation_command','translation_center','translation_release')]
  need([(e['seconds'],e['input31']) for e in edges]==[(14,driven),(16,0o37777),(17,0o77777)],'Wrong THC/center/detent contacts')
  hold=[e for e in f['commands'] if e.get('event')=='translation_hold_readback'];need(len(hold)==1 and hold[0]['seconds']==17.5 and hold[0]['word']==0,'Original hold not confirmed')
  fuel=f['final']['configuration']['fuel_kg'];rcsfuel=f['final']['configuration']['rcs']['fuel_kg'];previous=None;outage=0;impulse=0.;ready=0
  for i,r in enumerate(rows,1):
   t=r['seconds'];need(abs(t-i*.02)<1e-8,'Clock gap');lm=r['lm'];a=r['atca'];q=r['feedback'];rcs=r['rcs'];driving=14+1e-8<t<=16+1e-8;manual=14+1e-8<t<=17+1e-8;lost=power and 14.4+1e-8<t<=14.8+1e-8;selected=t<=18+1e-8
   need(bool(lm['channel30']&0o1000)==selected,'Wrong authority boundary')
   if t>14+1e-8:need(lm['input31']==(driven if driving else 0o37777 if manual else 0o77777),'Incorrect delivered crew controls')
   need(a['configuration']['powered']==(not lost) and not a['configuration']['failed'] and a['configuration']['translation_control'],'Incorrect ATCA availability');outage+=lost
   need(not a['configuration'].get('output_faults') and a['configuration'].get('mode_fault','none')=='none','Hidden contact fault')
   need(r['guidance_power'],'Computer power lost')
   need(q==f['feedback_trace'][i-1] and q['faults'] is None and q['mode']==a['configuration']['mode_control'],'Incorrect receiving/mode record')
   if t>12+1e-8:need(q['mode']=='attitude_hold','Wrong operating mode')
   ch=lm['channel30'];truth={0o40000:not bool(ch&0o1000) or (q['mode']=='attitude_hold' and not lm['input31']&0o40000),0o20000:q['mode']=='auto',0o10000:r['engine_on'] and not q['ascent'],0o4000:r['engine_on'] and q['ascent'],0o2000:not bool(ch&1),0o1000:not bool(ch&0o10)}
   word=q['prior']
   for mask,on in truth.items():word=word&~mask if on else word|mask
   need(word==q['delivered']==q['observed'] and all(q['lm'][k]==lm[k] for k in ('channel30','input31')),'Wrong original receiving contacts')
   if lost or not selected:need(a['jet_words']==[0,0],'Unpowered/disconnected outputs')
   if lost:need(all(j['level']==0 and not j['commanded'] for j in rcs['jets']),'Unpowered valves fired')
   if t>14:need(not r['engine_on'] and r['aps']['average_thrust_n']==0 and not r['aps']['maintained_on'],'Translation restarted main engine')
   need(0<=r['fuel_kg']<=fuel and 0<=rcs['fuel_kg']<=rcsfuel,'Inventory refill');fuel=r['fuel_kg'];rcsfuel=rcs['fuel_kg']
   if previous:
    force=[0.,0.,0.];burned=0.
    need(len(rcs['jets'])==16,'Incomplete jet inventory')
    for j,old,configured in zip(rcs['jets'],previous['rcs']['jets'],f['final']['configuration']['rcs']['jets']):
     need(all(j[k]==configured[k] for k in ('name','direction_body','isp_s','thrust_n')),'Jet geometry or calibration changed')
     need(j['name']==old['name'],'Jet identity changed');delta=j['impulse_n_s']-old['impulse_n_s'];need(delta>=0,'Impulse ledger reversed')
     for k in range(3):force[k]+=delta*j['direction_body'][k]/.02
     burned+=delta/(j['isp_s']*9.80665)
    need(max(abs(x-y) for x,y in zip(force,rcs['force_body_n']))<1e-7,'Physical force differs from independent impulse ledger')
    need(abs(previous['rcs']['fuel_kg']-rcs['fuel_kg']-burned)<1e-10,'Impulse/fuel ledger mismatch')
   if driving and t>14.1 and not lost:
    if direction:
     need(direction*rcs['force_body_n'][axis]>=2*444.82-1e-7,'Requested translation force absent or reversed');impulse+=direction*rcs['force_body_n'][axis]*.02;ready+=1
    else:need(max(abs(x) for x in rcs['force_body_n'])<1e-7,'Opposed contacts produced net translation')
   if 16.1<t<17.00001:need(max(abs(x) for x in rcs['force_body_n'])<1e-7,'Centered THC retained net translation')
   if i%10==0:
    v=f['trace'][i//10-1]['vehicle'];need(r['rcs']==v['rcs'] and r['aps']==v['ascent_engine'] and r['body_rate_rad_s']==v['body_rate_rad_s'] and r['position_m']==v['position_m'] and r['velocity_m_s']==v['velocity_m_s'],'Sampled physical history differs')
   previous=r
  need(outage==(20 if power else 0),'Incomplete outage')
  if direction:need(ready>60 and impulse>1000,'Insufficient real commanded impulse')
  end=f['final'];need(len(end['stage_events'])==1 and end['ascent_engine']['burned_kg']>0,'Powered staging absent')
  need(end['rcs']==rows[-1]['rcs'] and end['position_m']==rows[-1]['position_m'],'Final state mismatch')
  need(rows[-1]['lm']['channel30']&4 and not rows[-1]['engine_on'] and end['ags_atca']['jet_words']==[0,0],'Unsafe handback')
  for n,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][n];epoch=Fraction(str(f['attachment_epoch']));start=c['start_cycles']-epoch*rate;stop=c['end_cycles']-(epoch+20)*rate
   need(0<=start<=limit and 0<=stop<=limit and abs(stop-start)<=limit,'Original clocks discontinuous')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
