"""Independent initialized-FP8 ATCA-supply flight evidence checks."""
import math
from fractions import Fraction

def assess(f):
 errors=[]
 def need(ok,msg):
  if not ok:errors.append(msg)
 try:
  case=f['case'];need(case in ('atca-unpowered','atca-failed','atca-power-interrupted'),'Wrong ATCA case');interrupted=case=='atca-power-interrupted';rows=f['trace'];need(bool(rows),'Missing physical trace');final=f['final'];cfg=final['configuration'];last=-1.;fuel=cfg['rcs']['fuel_kg'];initial=fuel
  lost=[x['seconds'] for x in f['commands'] if x.get('event')=='interrupt_atca_after_ignition'];restored=[x['seconds'] for x in f['commands'] if x.get('event')=='restore_atca_power']
  need(len(lost)==len(restored)==int(interrupted),'Wrong interruption count')
  if interrupted:need(0<lost[0]<restored[0]<10 and abs(restored[0]-lost[0]-.4)<1e-8,'Invalid physical interruption interval')
  off_rows=[];original_on=False
  for row in rows:
   t=row['seconds'];v=row['vehicle'];a=v['ags_atca'];current=v['rcs']['fuel_kg'];word=row['ags_ports'][16]
   need(type(t) in (int,float) and math.isfinite(t) and t>last and t==v['seconds'],'Nonmonotone physical epoch');last=t
   need(math.isfinite(current) and 0<=current<=fuel+1e-9,'RCS inventory refill');fuel=current
   need(v['flight_services']['guidance_power_available'],'Guidance power lost in actuator-only fault')
   original_on |= not word&0o2000 and bool(word&0o1000)
   unavailable=not a['configuration']['powered'] or a['configuration']['failed']
   if unavailable:
    need(a['jet_words']==[0,0],'Unpowered/failed ATCA retained jet drive');off_rows.append(row)
   if not interrupted and t<18:need(current==initial and not v['stage_events'] and v['ascent_engine']['burned_kg']==0,'Unavailable ullage produced staging or burn')
  need(final==rows[-1]['vehicle'] and abs(last-20)<1e-8,'Incomplete or substituted final state')
  need(original_on==interrupted,'Original ignition does not match physical ullage availability')
  need(len(final['stage_events'])==int(interrupted),'Incorrect stage release count')
  if interrupted:
   need(len(off_rows)>=2 and max(x['vehicle']['rcs']['fuel_kg'] for x in off_rows)-min(x['vehicle']['rcs']['fuel_kg'] for x in off_rows)<1e-12,'RCS consumed fuel with ATCA unpowered')
   need(all(x['vehicle']['ascent_engine']['burned_kg']>0 for x in off_rows),'Interruption did not occur after physical ignition')
   events=final['ags_atca']['power_events'];need(events==[dict(seconds=lost[0],event='atca_power_lost'),dict(seconds=restored[0],event='atca_power_restored')],'Power event history differs')
   after=[x for x in rows if restored[0]<x['seconds']<18];need(bool(after) and any(any(x['vehicle']['ags_atca']['jet_words']) for x in after),'No resumed original-error-driven jet control')
  else:
   c=final['ags_atca']['configuration'];need(c['powered']==(case!='atca-unpowered') and c['failed']==(case=='atca-failed'),'Fault declaration changed')
  need(final['ascent_engine']['average_thrust_n']==0 and not final['ascent_engine']['maintained_on'],'Unsafe final APS command')
  returns=[x for x in f['commands'] if x.get('event')=='crew_return_pgns'];need(len(returns)==1 and returns[0]['seconds']==18 and returns[0]['channel30']&4 and not returns[0]['channel30']&0o1000,'Missing disarmed PGNS return')
  for name,rate,limit in [('LM',Fraction(1024000,12),1),('AGS',Fraction(1024000),106)]:
   c=f['clock_evidence']['computers'][name];epoch=Fraction(str(f['attachment_epoch']));start=c['start_cycles']-epoch*rate;end=c['end_cycles']-(epoch+20)*rate
   need(0<=start<=limit and 0<=end<=limit and abs(end-start)<=limit,'Original clock reset')
 except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,historical_trajectory_validated=False,guidance_power_loss_qualified=False)
