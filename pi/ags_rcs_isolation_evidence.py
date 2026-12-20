"""Independent contact/impulse audit; engineering isolation, not hardware qualification."""
from fractions import Fraction
CASES=('rcs-group-isolated','rcs-all-isolated')
PAIRS=((2,4),(5,8),(1,3),(6,7),(14,16),(13,15),(9,12),(10,11))
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  case=f['case'];need(case in CASES,'Unknown case');mask=1 if case==CASES[0] else 255
  events=[e for e in f['commands'] if e.get('event') in ('crew_rcs_isolate','crew_rcs_restore')]
  need(len(events)==2 and [e['event'] for e in events]==['crew_rcs_isolate','crew_rcs_restore'],'Missing isolation/restoration')
  need(abs(events[0]['seconds']-8)<1e-8 and abs(events[1]['seconds']-8.4)<1e-8,'Wrong contact boundaries')
  initial=events[0]['prior_channel32'];need(initial&255==255,'Initially isolated fixture')
  need(events[0]['channel32']==initial&~mask and events[1]['channel32']==initial,'Wrong contact words')
  rows=f['rcs_contact_trace'];need(len(rows)==33,'Incomplete boundary trace');previous=None;inhibited=0;restored_impulse=False;active_before=False
  for i,row in enumerate(rows):
   t=row['seconds'];need(abs(t-(7.98+i*.02))<1e-8,'Missing physical boundary')
   isolated=8+1e-8<t<8.4+1e-8;word=initial&~mask if isolated else initial;need(row['input32']==word,'Incorrect original input sample')
   jets=row['rcs']['jets'];need(len(jets)==16,'Missing jets');need(row['atca']['configuration']['powered'] and not row['atca']['configuration']['failed'],'ATCA outage masks isolation')
   for j in jets:
    n=int(j['name'].split('-')[-1]);bit=next(k for k,pair in enumerate(PAIRS,1) if n in pair)
    need(j['crew_disable_bit']==bit,'Wrong jet/contact mapping');disabled=not bool(word&(1<<(bit-1)))
    need(j['crew_disabled']==disabled,'Physical contact differs from input')
    if previous:
     old=next(v for v in previous['rcs']['jets'] if v['name']==j['name']);delta=j['impulse_n_s']-old['impulse_n_s'];need(delta>=0,'Impulse ledger reversed')
     if disabled:need(delta==0 and j['level']==0 and not j['commanded'],'Isolated jet produced impulse');inhibited+=1
     if mask&(1<<(bit-1)) and delta>0:
      if t<=8+1e-8:active_before=True
      if t>8.4+1e-8:restored_impulse=True
   if previous:need(row['rcs']['fuel_kg']<=previous['rcs']['fuel_kg'],'RCS refill')
   if isolated and mask==255:need(row['rcs']['force_body_n']==[0,0,0] and row['rcs']['torque_body_nm']==[0,0,0],'All-isolated wrench not zero')
   previous=row
  need(active_before and restored_impulse,'Isolation did not bracket actual jet firing')
  need(inhibited==20*(2 if mask==1 else 16),'Missing isolated actuator intervals')
  fuel=f['final']['configuration']['fuel_kg'];rcs=f['final']['configuration']['rcs']['fuel_kg']
  for row in f['trace']:
   v=row['vehicle'];need(0<=v['fuel_kg']<=fuel and 0<=v['rcs']['fuel_kg']<=rcs,'Flight inventory refill');fuel=v['fuel_kg'];rcs=v['rcs']['fuel_kg']
  end=f['final'];need(len(end['stage_events'])==1 and end['ascent_engine']['burned_kg']>0,'No powered staged abort')
  need(end['ascent_engine']['average_thrust_n']==0 and not end['ascent_engine']['maintained_on'],'Final APS cutoff absent')
  handback=[e for e in f['commands'] if e.get('event')=='crew_return_pgns'];need(len(handback)==1 and handback[0]['channel30']&4 and not handback[0]['channel30']&0o1000,'Disarmed PGNS handback absent')
  for name,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));need(0<=c['start_cycles']-epoch*rate<=limit and 0<=c['end_cycles']-(epoch+20)*rate<=limit,'Clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError,StopIteration) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
