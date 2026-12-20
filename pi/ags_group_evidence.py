"""Independent individual jet-group isolation and restoration acceptance."""
from fractions import Fraction
CASES={'group-recovery-1-p0': (0, 1, 0, 1, 1, 0), 'group-recovery-1-p1': (0, 1, 0, 1, 1, 1), 'group-recovery-2-p0': (0, 1, 0, -1, 2, 0), 'group-recovery-2-p1': (0, 1, 0, -1, 2, 1), 'group-recovery-3-p0': (0, 1, 0, 1, 3, 0), 'group-recovery-3-p1': (0, 1, 0, 1, 3, 1), 'group-recovery-4-p0': (0, 1, 0, 1, 4, 0), 'group-recovery-4-p1': (0, 1, 0, 1, 4, 1), 'group-recovery-5-p0': (0, 1, 0, 1, 5, 0), 'group-recovery-5-p1': (0, 1, 0, 1, 5, 1), 'group-recovery-6-p0': (0, 1, 0, 1, 6, 0), 'group-recovery-6-p1': (0, 1, 0, 1, 6, 1), 'group-recovery-7-p0': (0, 1, 0, -1, 7, 0), 'group-recovery-7-p1': (0, 1, 0, -1, 7, 1), 'group-recovery-8-p0': (0, 1, 0, 1, 8, 0), 'group-recovery-8-p1': (0, 1, 0, 1, 8, 1)}
PAIRS=((2,4),(5,8),(1,3),(6,7),(14,16),(13,15),(9,12),(10,11))
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok and why not in errors:errors.append(why)
 try:
  ra,rs,ta,ts,group,phase=CASES[f['case']];directions=[rs if k==ra else 0 for k in range(3)];rows=f['combined_trace'];need(len(rows)==1600 and len(f['feedback_trace'])==1600 and len(f['trace'])==160,'Incomplete retained history')
  edges=[e for e in f['commands'] if e.get('event')=='coupled_crew_contact'];expected_edges=[]
  for t,sign in ((14,1),(16,0),(18,-1),(20,0),(22,1),(24,-1),(26,0),(28,0)):
   word=0o77777 if t==28 else 0o37777
   if sign:
    for (pos,neg),d in ((((5,6),(1,2),(3,4))[ra],rs),(((7,8),(9,10),(11,12))[ta],ts)):
     word &= ~(1<<((pos if sign*d>0 else neg)-1))
   expected_edges.append((t,word,sign))
  need([(e['seconds'],e['input31'],e['sign']) for e in edges]==expected_edges,'Crew reversal sequence differs')
  holds=[e for e in f['commands'] if e.get('event')=='coupled_hold_readback'];need([(e['seconds'],e['word']) for e in holds]==[(17.5,0),(29.5,0)],'Original hold not retained')
  isolate_at=22.4+.02*phase;restore_at=22.8+.02*phase
  fuel=f['final']['configuration']['fuel_kg'];rcsfuel=f['final']['configuration']['rcs']['fuel_kg'];previous=None;isolated_count=lost_count=0;counts=[0]*4;active_before=active_after=False;disabled_samples=0
  for i,r in enumerate(rows,1):
   t=r['seconds'];need(abs(t-i*.02)<1e-8,'Physical clock gap');lm=r['lm'];a=r['atca'];q=r['feedback'];rcs=r['rcs'];isolated=isolate_at+1e-8<t<=restore_at+1e-8;lost=24.4+1e-8<t<=24.8+1e-8;selected=t<=30+1e-8
   isolated_count+=isolated;lost_count+=lost
   if t>isolate_at:
    prior=rows[1119+phase]['lm']['channel32'];need(lm['channel32']==(prior&~(1<<(group-1)) if isolated else prior),'Unrelated crew contact changed')
   need(bool(lm['channel30']&0o1000)==selected,'Wrong authority epoch')
   if t>14+1e-8:
    expected=next(word for at,word,sign in reversed(expected_edges) if t>at+1e-8)
    need(lm['input31']==expected,'Incorrect control or reversal contact')
   need(lm['channel32']&255==((255&~(1<<(group-1))) if isolated else 255),'Crew isolation disappeared')
   need(a['configuration']['powered']==(not lost) and not a['configuration']['failed'] and a['configuration']['translation_control'],'Wrong ATCA supply/control')
   need(not a['configuration'].get('output_faults') and a['configuration'].get('mode_fault','none')=='none','Hidden contact fault')
   need(r['guidance_power'],'Actuator recovery interrupted computers')
   need(q==f['feedback_trace'][i-1] and q['faults'] is None and q['mode']==a['configuration']['mode_control'],'Receiving history differs')
   if t>12+1e-8:need(q['mode']=='attitude_hold','Wrong operating mode')
   ch=lm['channel30'];truth={0o40000:not bool(ch&0o1000) or(q['mode']=='attitude_hold' and not lm['input31']&0o40000),0o20000:q['mode']=='auto',0o10000:r['engine_on'] and not q['ascent'],0o4000:r['engine_on'] and q['ascent'],0o2000:not bool(ch&1),0o1000:not bool(ch&0o10)}
   word=q['prior']
   for mask,on in truth.items():word=word&~mask if on else word|mask
   need(word==q['delivered']==q['observed'] and all(q['lm'][k]==lm[k] for k in ('channel30','input31')),'Original receiving word wrong')
   if lost or not selected:need(a['jet_words']==[0,0],'Unavailable ATCA output active')
   if isolated or lost:need(all(j['level']==0 and not j['commanded'] for j in rcs['jets'] if lost or j['crew_disable_bit']==group),'Isolated/unpowered valve fired')
   if t>14:need(not r['engine_on'] and r['aps']['average_thrust_n']==0 and not r['aps']['maintained_on'],'Recovery restarted main engine')
   need(0<=r['fuel_kg']<=fuel and 0<=rcs['fuel_kg']<=rcsfuel,'Inventory refill');fuel=r['fuel_kg'];rcsfuel=rcs['fuel_kg']
   if previous:
    force=[0.,0.,0.];torque=[0.,0.,0.];burned=0.;need(len(rcs['jets'])==16,'Jet inventory incomplete')
    for j,old,c in zip(rcs['jets'],previous['rcs']['jets'],f['final']['configuration']['rcs']['jets']):
     need(all(j[k]==c[k] for k in ('name','direction_body','location_body_m','isp_s','thrust_n')) and j['name']==old['name'],'Geometry changed');delta=j['impulse_n_s']-old['impulse_n_s'];need(delta>=0,'Impulse reversed')
     for k in range(3):force[k]+=delta*j['direction_body'][k]/.02
     x,y,z=j['location_body_m'];fx,fy,fz=[delta*v/.02 for v in j['direction_body']]
     moment=[y*fz-z*fy,z*fx-x*fz,x*fy-y*fx]
     for k in range(3):torque[k]+=moment[k]
     burned+=delta/(j['isp_s']*9.80665)
     bit=next(k for k,pair in enumerate(PAIRS,1) if int(j['name'].split('-')[-1]) in pair)
     need(j['crew_disable_bit']==bit,'Wrong jet-group contact mapping')
     need(j['crew_disabled']==(not bool(lm['channel32']&(1<<(bit-1)))),'Physical isolation contact mismatch')
     if isolated and bit==group:disabled_samples+=1
     if lost or isolated and bit==group:need(delta==0,'Isolated/outage interval delivered impulse')
     if bit==group and delta>0:
      if isolate_at-.2<t<=isolate_at+1e-8:active_before=True
      if restore_at+.1<t<=24+1e-8:active_after=True
    need(max(abs(x-y) for x,y in zip(force,rcs['force_body_n']))<1e-7,'Independent impulse/force mismatch')
    need(max(abs(x-y) for x,y in zip(torque,rcs['torque_body_nm']))<1e-7,'Independent impulse/torque mismatch')
    need(abs(previous['rcs']['fuel_kg']-rcs['fuel_kg']-burned)<1e-10,'Independent impulse/fuel mismatch')
   # Isolation can interrupt one member of a held couple immediately.
   # Allow the existing 0.1-second settling envelope for reallocation.
   if t>14.1 and not(isolate_at<t<=isolate_at+.1):need(all(abs(rcs['force_body_n'][k])<1e-7 for k in range(3) if k!=ta),'Coupled control introduced unrequested translation')
   if any(start+.1<t<=start+1.9 for start in (16,20,26)):need(max(map(abs,rcs['force_body_n']))<1e-7,'Centered translation persisted')
   for segment,(start,sign) in enumerate(((14,1),(18,-1),(22,1),(24,-1))):
    if start+.1<t<=start+2+1e-8 and not(isolated or lost) and not(restore_at<t<restore_at+.1):need(sign*ts*rcs['force_body_n'][ta]>=889.64-1e-7,'Requested translation missing or reversed')
    if start+1.8<t<=start+2+1e-8:
     counts[segment]+=1
     for axis,d in enumerate(directions):need(abs(r['body_rate_rad_s'][axis]-.1*sign*d)<.025,'Combined rotation did not reach signed demand')
   if any(start+.8<t<=start+1.9 for start in (16,20,26)):need(max(abs(x) for x in r['body_rate_rad_s'])<.025,'Centered rotation did not damp rates')
   if i%10==0:
    v=f['trace'][i//10-1]['vehicle'];need(r['rcs']==v['rcs'] and r['aps']==v['ascent_engine'] and r['position_m']==v['position_m'] and r['velocity_m_s']==v['velocity_m_s'] and r['body_rate_rad_s']==v['body_rate_rad_s'],'Physical history differs')
   previous=r
  need(isolated_count==20 and lost_count==20 and disabled_samples==40,'Recovery interval missing')
  need(active_before and active_after,'Isolated group did not bracket actual firing')
  need(all(n==10 for n in counts),'Incomplete rate-acquisition windows')
  end=f['final'];need(len(end['stage_events'])==1 and end['ascent_engine']['burned_kg']>0,'Initial powered staging missing')
  need(rows[-1]['rcs']==end['rcs'] and rows[-1]['position_m']==end['position_m'],'Endpoint differs')
  need(rows[-1]['lm']['channel30']&4 and end['ags_atca']['jet_words']==[0,0],'Unsafe final handback')
  for n,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][n];epoch=Fraction(str(f['attachment_epoch']));start=c['start_cycles']-epoch*rate;stop=c['end_cycles']-(epoch+32)*rate
   need(0<=start<=limit and 0<=stop<=limit and abs(stop-start)<=limit,'Original clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError,StopIteration) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
