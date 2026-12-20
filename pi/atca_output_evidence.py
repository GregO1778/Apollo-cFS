"""Independent electrical-output/physical-isolation audit; engineering fault envelope."""
from fractions import Fraction
CASES=('rcs-output-on','rcs-output-off')
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  case=f['case'];need(case in CASES,'Unknown case');on=case==CASES[0];faults={('stuck_on' if on else 'stuck_off'):[2,0]}
  injected=[e for e in f['commands'] if e.get('event')=='inject_atca_output_contact'];need(len(injected)==1 and abs(injected[0]['seconds']-7.6)<1e-8 and injected[0]['faults']==faults,'Missing fault boundary')
  events=[e for e in f['commands'] if e.get('event') in ('crew_rcs_isolate','crew_rcs_restore')]
  need(len(events)==2 and abs(events[0]['seconds']-8)<1e-8 and abs(events[1]['seconds']-18.4)<1e-8,'Unsafe isolation/restoration boundaries')
  initial=events[0]['prior_channel32'];need(initial&255==255 and events[0]['channel32']==initial&~1 and events[1]['channel32']==initial,'Wrong crew contacts')
  rows=f['rcs_contact_trace'];need(len(rows)==1000,'Incomplete physical history');previous=None;overridden=False;isolated_count=0;forced_impulse=False
  for i,row in enumerate(rows,1):
   t=row['seconds'];need(abs(t-i*.02)<1e-8,'Missing physical epoch');a=row['atca'];r=row['rcs'];selected=bool(row['input30']&0o1000);faulted=t>7.6+1e-8;isolated=8+1e-8<t<=18.4+1e-8
   need(selected==(t<=18+1e-8),'Wrong authority boundary');need(row['input32']==(initial&~1 if isolated else initial),'Wrong physical contact input')
   need(a['configuration']['powered'] and not a['configuration']['failed'],'Power failure masked contact fault')
   if faulted:
    need(a['configuration']['output_faults']==faults,'Fault silently changed');raw=a['commanded_jet_words'];expected=[(raw[0]|2) if on else (raw[0]&~2),raw[1]] if selected else [0,0]
    need(a['jet_words']==expected,'Fault delivery or authority isolation incorrect');overridden|=selected and expected!=raw
   for j in r['jets']:
    n=int(j['name'].split('-')[-1]);disabled=isolated and n in (2,4)
    need(j['crew_disabled']==disabled,'Jet isolation indication wrong')
    if previous:
     old=previous['rcs']['jets'][n-1];need(old['name']==j['name'],'Jet ordering changed');delta=j['impulse_n_s']-old['impulse_n_s'];need(delta>=0,'Reversed impulse ledger')
     if disabled:need(delta==0 and not j['commanded'] and j['level']==0,'Isolated jet fired');isolated_count+=1
     if n==2 and faulted and selected and not isolated:
      if on:forced_impulse|=delta>0
      else:need(delta==0 and not j['commanded'],'Open contact passed thrust')
   if previous:need(0<=r['fuel_kg']<=previous['rcs']['fuel_kg'],'RCS refill')
   previous=row
  need(overridden,'Fault never overrode a real allocator request');need(isolated_count==1040,'Incomplete isolation interval')
  if on:need(forced_impulse,'Stuck output never produced physical impulse')
  end=f['final'];need(len(end['stage_events'])==1 and end['ascent_engine']['burned_kg']>0,'No powered abort');need(end['ascent_engine']['average_thrust_n']==0 and not end['ascent_engine']['maintained_on'],'APS cutoff absent')
  need(end['ags_atca']['configuration']['output_faults']==faults and end['ags_atca']['jet_words']==[0,0],'Fault erased or backup still connected')
  fuel=end['configuration']['fuel_kg']
  for row in f['trace']:
   need(0<=row['vehicle']['fuel_kg']<=fuel,'Main propellant refill');fuel=row['vehicle']['fuel_kg']
  for name,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));need(0<=c['start_cycles']-epoch*rate<=limit and 0<=c['end_cycles']-(epoch+20)*rate<=limit,'Clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
