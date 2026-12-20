"""Independent AGS receiving-contact truth/readback and physical-engine audit."""
from fractions import Fraction
CASES=('ces-feedback-on','ces-feedback-off')
REMAINING_CASES=tuple('ces-feedback-'+name+'-'+suffix for name in ('followup','auto','dps_on','abort','abort_stage') for suffix in ('on','off'))
SIGNALS={'followup':0o40000,'auto':0o20000,'dps_on':0o10000,'aps_on':0o4000,'abort':0o2000,'abort_stage':0o1000}
INHIBITED=('ces-feedback-followup-on','ces-feedback-auto-off','ces-feedback-abort_stage-off')
def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  case=f['case'];need(case in CASES+REMAINING_CASES,'Unknown case');asserted=case.endswith('-on');name='aps_on' if case in CASES else case.removeprefix('ces-feedback-').rsplit('-',1)[0];mask_fault=SIGNALS[name];fault={name:'stuck_asserted' if asserted else 'stuck_deasserted'};injection=9. if name=='dps_on' else 7.6
  events=[e for e in f['commands'] if e.get('event')=='inject_ces_feedback_contact'];need(len(events)==1 and abs(events[0]['seconds']-injection)<1e-8 and events[0]['faults']==fault,'Wrong fault boundary')
  rows=f['feedback_trace'];need(len(rows)==1000 and len(f['trace'])==100,'Incomplete flight trace');contradictions=0
  for i,row in enumerate(rows,1):
   t=row['seconds'];need(abs(t-i*.02)<1e-8,'Wrong physical epoch');injected=t>injection+1e-8;need(row['faults']==(fault if injected else None),'Fault repaired or changed')
   ch=row['lm']['channel30'];manual=row['mode']=='attitude_hold' and not row['lm']['input31']&0o40000;engine=row['physical_engine_on'];ascent=row['ascent']
   truth={0o40000:not bool(ch&0o1000) or manual,0o20000:row['mode']=='auto',0o10000:engine and not ascent,0o4000:engine and ascent,0o2000:not bool(ch&1),0o1000:not bool(ch&0o10)}
   expected=row['prior']
   for mask,on in truth.items():expected=expected&~mask if on else expected|mask
   if injected:
    contradictions+=int(truth[mask_fault]!=asserted);expected=expected&~mask_fault if asserted else expected|mask_fault
   need(row['delivered']==expected and row['observed']==expected,'Wrong receiving contact or original input readback')
   need(expected&~0o77000==row['prior']&~0o77000,'Unowned input bits changed')
   if i%10==0:
    v=f['trace'][i//10-1]['vehicle'];need(v['engine_on']==engine,'Feedback altered physical engine truth');need((v['propulsion_attachment']['owner']=='released-stage')==ascent,'Wrong physical stage truth')
  need(contradictions>0,'Fault never contradicted physical truth')
  if name=='dps_on':
   need(any(r['physical_engine_on'] and not r['ascent'] and r['seconds']>injection for r in rows),'No real DPS burn under injected fault')
   need(f['final']['configuration']['main_engine_control']=='selected' and f['final']['configuration']['attached_stage']['fuel_kg']==50,'Wrong initial DPS loading/control')
   need(0<f['final']['propulsion_attachment']['stage_fuel_kg']<50,'DPS did not consume finite stage fuel')
   need(abs(f['final']['descent_engine']['burned_kg']+f['final']['propulsion_attachment']['stage_fuel_kg']-50)<1e-8,'DPS fuel ledger mismatch')
   powered=[r['vehicle'] for r in f['trace'] if r['vehicle']['engine_on'] and r['vehicle']['propulsion_attachment']['owner']=='attached-stage']
   need(bool(powered) and all(v['descent_engine']['manual_throttle_active'] and v['descent_engine']['applied_command_fraction']==.5 and abs(v['descent_engine']['average_thrust_n']-20000)<1e-6 for v in powered),'AGS manual DPS thrust not delivered')
  if name=='abort':
   edges=[e for e in f['commands'] if e.get('event')=='crew_abort_contact'];need(len(edges)==2 and [e['asserted'] for e in edges]==[True,False] and abs(edges[0]['seconds']-8)<1e-8 and abs(edges[1]['seconds']-9)<1e-8,'Missing real ABORT contact exercise')
  end=f['final'];need(len(end['stage_events'])==(0 if case in INHIBITED else 1) and (end['ascent_engine']['burned_kg']>0)==(case not in INHIBITED),'Wrong staged/powered or inhibited response')
  if case in INHIBITED:need(not any(r['physical_engine_on'] for r in rows) and end['fuel_kg']==end['configuration']['fuel_kg'],'Inhibited automatic ignition produced thrust/fuel loss')
  need(not end['engine_on'] and end['ascent_engine']['average_thrust_n']==0 and not end['ascent_engine']['maintained_on'],'Physical cutoff absent')
  need(not rows[-1]['lm']['channel30']&0o1000 and rows[-1]['lm']['channel30']&4,'Disarmed PGNS handback absent')
  fuel=end['configuration']['fuel_kg'];rcs=end['configuration']['rcs']['fuel_kg'];stage_fuel=end['configuration']['attached_stage']['fuel_kg']
  for row in f['trace']:
   v=row['vehicle'];need(0<=v['fuel_kg']<=fuel and 0<=v['rcs']['fuel_kg']<=rcs,'Inventory refill');fuel=v['fuel_kg'];rcs=v['rcs']['fuel_kg'];need(0<=v['propulsion_attachment']['stage_fuel_kg']<=stage_fuel,'Stage inventory refill');stage_fuel=v['propulsion_attachment']['stage_fuel_kg']
  for name,rate,limit in (('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)):
   c=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));need(0<=c['start_cycles']-epoch*rate<=limit and 0<=c['end_cycles']-(epoch+20)*rate<=limit,'Original clock discontinuity')
 except (KeyError,TypeError,IndexError,ValueError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False)
