"""Independent combined-fault persistence, power and physical recovery audit.

Acceptance is limited to the six documented engineering scenarios. This audit
reconstructs receiving contacts and physical isolation rather than trusting the
flight harness's pass flag or fault-injection helper.
"""
from fractions import Fraction
BASES={
 'combined-output-on-recovery':'rcs-output-on',
 'combined-output-off-recovery':'rcs-output-off',
 'combined-aps-on-recovery':'aps-on-asserted',
 'combined-aps-off-recovery':'aps-off-open',
 'combined-ces-cancel-feedback':'ces-interrupted-cancelled',
 'combined-ces-fire-feedback':'ces-fire-open',
}
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok and why not in errors:errors.append(why)
 try:
  case=f['case'];base=BASES[case];need(f['base_case']==base,'Incorrect base sequence')
  output=base.startswith('rcs-');aps=base.startswith('aps-');ces=base.startswith('ces-');cancel=base=='ces-interrupted-cancelled'
  fault={'abort_stage' if cancel else 'aps_on':'stuck_asserted' if ces else 'stuck_deasserted'}
  output_fault={('stuck_on' if base=='rcs-output-on' else 'stuck_off'):[2,0]}
  command_fault={('on' if base=='aps-on-asserted' else 'off'):('stuck_asserted' if base=='aps-on-asserted' else 'stuck_deasserted')}
  if aps:
   hold=[e for e in f['commands'] if e.get('event')=='combined_original_hold_readback']
   need(len(hold)==1 and hold[0]['seconds']==13.2 and hold[0]['word']==0,'Early original DEDA hold not observed')
   disarm=[e for e in f['commands'] if e.get('event')=='combined_early_disarm']
   need(len(disarm)==1 and disarm[0]['seconds']==9 and disarm[0]['channel30']&4,'Early independent disarm absent')
  rows=f['combined_trace'];need(len(rows)==1000 and len(f['feedback_trace'])==1000 and len(f['trace'])==100,'Incomplete physical history')
  off,on=(14.2,14.6) if aps else (8.2,8.6);previous=None;contradictions=0;overrides=0;forced=0;outage=0
  fuel=f['final']['configuration']['fuel_kg'];rcsfuel=f['final']['configuration']['rcs']['fuel_kg']
  for i,r in enumerate(rows,1):
   t=r['seconds'];need(abs(t-i*.02)<1e-8,'Discontinuous physical epoch');q=r['feedback'];need(q==f['feedback_trace'][i-1],'Receiving trace differs')
   lm=r['lm'];a=r['atca'];e=r['aps'];rcs=r['rcs'];selected=bool(lm['channel30']&0o1000);active=t>7.6+1e-8;lost=off+1e-8<t<=on+1e-8
   need(q['mode']==a.get('effective_mode',a['configuration']['mode_control']),'False reported ATCA mode')
   if i%10==0:
    v=f['trace'][i//10-1]['vehicle']
    need(r['fuel_kg']==v['fuel_kg'] and r['rcs']==v['rcs'] and r['aps']==v['ascent_engine'] and r['atca']==v['ags_atca'] and r['ces']==v['ces_sequence'],'Vehicle evidence disagrees with interval trace')
   need(r['guidance_power'],'Computer power lost in actuator-only test')
   need(selected==(t<=18+1e-8),'Unexpected authority switch')
   need(q['faults']==(fault if active else None),'Receiving fault erased or changed')
   need(all(q['lm'][k]==lm[k] for k in ('channel30','input31')),'Receiving contact source mismatch')
   ch=lm['channel30'];manual=q['mode']=='attitude_hold' and not lm['input31']&0o40000
   truth={0o40000:not bool(ch&0o1000) or manual,0o20000:q['mode']=='auto',0o10000:r['engine_on'] and not q['ascent'],0o4000:r['engine_on'] and q['ascent'],0o2000:not bool(ch&1),0o1000:not bool(ch&0o10)}
   word=q['prior']
   for mask,value in truth.items():word=word&~mask if value else word|mask
   if active:
    mask=0o1000 if cancel else 0o4000;asserted=ces;contradictions+=truth[mask]!=asserted;word=word&~mask if asserted else word|mask
   need(q['delivered']==word==q['observed'],'Original receiving word differs')
   need(word&~0o77000==q['prior']&~0o77000,'Unowned receiving bits changed')
   need(r['engine_on']==q['physical_engine_on'] and (r['stages']==1)==q['ascent'],'Physical truth mismatch')
   need(0<=r['fuel_kg']<=fuel and 0<=rcs['fuel_kg']<=rcsfuel,'Propellant refill');fuel=r['fuel_kg'];rcsfuel=rcs['fuel_kg']
   if not cancel:
    powered=(r['ces'] if ces else a)['configuration']['powered'];need(powered==(not lost),'Incorrect actuator supply boundary')
    if lost:outage+=1
   if not ces:
    if lost or not selected:need(a['jet_words']==[0,0],'Unpowered/disconnected ATCA output')
   if output:
    isolated=8+1e-8<t<=18.4+1e-8
    need((lm['channel32']&1==0)==isolated,'Crew isolation changed during recovery')
    if active:
     need(a['configuration']['output_faults']==output_fault,'Output fault repaired by recovery')
     raw=a['commanded_jet_words'];expected=[(raw[0]|2) if base=='rcs-output-on' else raw[0]&~2,raw[1]] if selected and not lost else [0,0]
     need(a['jet_words']==expected,'Output fault/power delivery wrong');overrides+=selected and not lost and raw!=expected
    for j in rcs['jets']:
     n=int(j['name'].split('-')[-1]);disabled=isolated and n in (2,4);need(j['crew_disabled']==disabled,'Physical isolation indication wrong')
     if previous:
      old=previous['rcs']['jets'][n-1];delta=j['impulse_n_s']-old['impulse_n_s'];need(delta>=0,'Reversed impulse ledger')
      if disabled:need(delta==0 and j['level']==0 and not j['commanded'],'Isolated jet fired after restoration')
      if active and selected and n==2 and not isolated:
       if base=='rcs-output-on':forced+=delta>0
       else:need(delta==0,'Open output delivered impulse')
   if aps:
    need(a['configuration']['mode_fault']=='stuck_auto' and a['effective_mode']=='auto','Mode fault repaired')
    need(e['command_contacts']['faults']==command_fault,'APS contact repaired')
    if t>9+1e-8:need(lm['channel30']&4 and e['average_thrust_n']==0 and not e['maintained_on'],'Power restoration restarted isolated APS')
   if ces:
    need(r['stages']==0 and e['burned_kg']==0 and r['fuel_kg']==f['final']['configuration']['fuel_kg'],'False indication bypassed staging inhibition')
    if not cancel:need(r['ces']['configuration']['faults']=={'fire_open':True},'CES fire fault repaired')
   previous=r
  need(contradictions>0,'Receiving fault never contradicted truth')
  if not cancel:need(outage==20,'Incomplete supply outage')
  if output:
   need(overrides>0,'Output fault never contradicted allocator')
   if base=='rcs-output-on':need(forced>0,'Stuck ON never produced impulse')
  if ces:
   from ces_relay_evidence import assess as relay_audit
   original=dict(f,case=base);need(relay_audit(original)['passed'],'Independent CES chronology failed')
  need(rows[-1]['rcs']==f['final']['rcs'] and rows[-1]['aps']==f['final']['ascent_engine'],'Endpoint evidence differs')
  end=f['final'];need(len(end['stage_events'])==(0 if ces else 1),'Unexpected stage count')
  need((end['ascent_engine']['burned_kg']>0)==(not ces),'Wrong powered outcome')
  need(not rows[-1]['engine_on'] and end['ascent_engine']['average_thrust_n']==0 and not end['ascent_engine']['maintained_on'],'Final cutoff absent')
  need(rows[-1]['lm']['channel30']&4 and end['ags_atca']['jet_words']==[0,0],'Unsafe final control handback')
  for n,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][n];epoch=Fraction(str(f['attachment_epoch']));start=c['start_cycles']-epoch*rate;stop=c['end_cycles']-(epoch+20)*rate
   need(0<=start<=limit and 0<=stop<=limit and abs(stop-start)<=limit,'Original clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)

