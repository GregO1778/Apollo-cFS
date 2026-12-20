"""Original-initialized attached LM supply outage and independent CES containment."""
import copy,itertools,math
from ags_qualified_initialization import Session
from ags_powered_abort import configuration
from lunar_environment import LunarEnvironment

def assess(report):
 errors=[]
 def need(ok,message):
  if not ok and message not in errors:errors.append(message)
 try:
  need(report['initialization_passed'],'Original initialization failed');rows=report['cases'];need(len(rows)==32,'Missing cases');seen=set()
  for case in rows:
   c=case['conditions'];key=tuple(c[k] for k in ('ags','abort','ces','transfer','backup'));seen.add(key)
   expected=(not c['ags']) and c['abort'] and c['ces'] and c['transfer'] and c['backup']
   before=case['computers_before'];after=case['computers_after'];need(before==after,'Original CPU/core changed during isolated coast')
   trace=case['trace'];need(len(trace)==20,'Missing outage intervals');initial=case['initial'];last=initial
   for i,frame in enumerate(trace,1):
    need(abs(frame['seconds']-.02*i)<1e-10,'Physical clock discontinuity')
    need(all(math.isfinite(v) for v in frame['position_m']+frame['velocity_m_s']+frame['body_rate_rad_s']),'Nonfinite dynamics')
    need(0<=frame['fuel_kg']<=last['fuel_kg'],'Main propellant refilled');last=frame
    q=frame['guidance_quarantine'];need(not q['navigation_valid'] and not q['automatic_restart_permitted'] and q['sensor_delivery']=='disconnected','Premature guidance reconnection')
    need(q['last_crew_contacts']==case['crew'],'Crew contacts changed silently')
    need(not frame['engine_on'],'Main engine energized during isolation')
   end=trace[-1];events=end['stage_events'];need(len(events)==int(expected),'Wrong release count')
   if expected:need(abs(events[0]['seconds']-.07)<1e-10,'Wrong independent CES/EDS event time')
   need(case['automatic_step_rejected'],'Automatic guidance admitted without recovery')
  need(len(seen)==32,'Duplicate or omitted fault combinations')
 except (KeyError,ValueError,TypeError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors)

def execute(bridge=None):
 s=Session(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization_passed=False,initialization=initial)
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 rows=[]
 for ags,abort,ces,transfer,backup in itertools.product((False,True),repeat=5):
  ch=state('LM')['channel30']|0o14
  ch=(ch|0o1000) if ags else ch&~0o1000
  if abort:ch&=~0o10
  s.command('LM','input',0o30,ch);s.command('LM','input',0o32,0o77777);s.command('LM','input',0o31,0o77777)
  lm=state('LM');crew=dict(channel30=lm['channel30'],channel32=lm['channel32'],input31=lm['input31'])
  assert crew==dict(channel30=ch,channel32=0o77777,input31=0o77777)
  cfg=configuration(initial,s.sequence/50);cfg['ces_sequence']['powered']=ces;cfg['flight_services']['transfer_failed']=not transfer;cfg['flight_services']['supplies']['ascent']['powered']=backup
  plant=LunarEnvironment(cfg);plant.isolate_guidance_power(allow_attached=True);before={n:state(n) for n in ('LM','AGS')};start=plant.snapshot();trace=[]
  for _ in range(20):plant.coast_without_guidance(.02,crew_contacts=crew);trace.append(plant.snapshot())
  if bridge:bridge.observe_for_recovery()
  after={n:state(n) for n in ('LM','AGS')};rejected=False
  try:plant.step(.02,0o777777,lm)
  except ValueError:rejected=True
  rows.append(dict(conditions=dict(ags=ags,abort=abort,ces=ces,transfer=transfer,backup=backup),crew=crew,initial=start,trace=trace,computers_before=before,computers_after=after,automatic_step_rejected=rejected))
 result=dict(initialization_passed=True,navigation=initial['navigation'],matrix=initial['matrix'],attachment_epoch=s.sequence/50,cases=rows)
 from ags_attached_outage_evidence import assess as audit
 result['audit']=audit(result);result['passed']=result['audit']['passed'];return result
