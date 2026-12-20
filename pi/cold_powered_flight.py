"""Original FP8 powered-mode continuation after qualified erased-core recovery.

Deterministic engineering contact faults and crew actions, not physical flight
calibration or a demonstrated historical APS restart procedure.
"""
import copy

def execute(s,p,initial,epoch):
 rows=[];events=[];advance=s.advance
 def state(n):return copy.deepcopy(s.bridge.states[n]['state']) if s.bridge else s.computers[n].status()
 def snapshot():
  return dict(seconds=p.elapsed,position=p.position[:],velocity=p.velocity[:],attitude=p.attitude[:],rate=p.rate[:],mass=p.dry+p.attached+p.fuel+p.rcs.fuel,fuel=p.fuel,rcs_fuel=p.rcs.fuel,stage_events=copy.deepcopy(p.stage_events),engine=p.engine,aps=p.ascent_engine.snapshot(),rcs_force=p.rcs.last_force[:],mode=p.ags_atca.mode,mode_request=p.ags_atca.config['mode_control'],mode_fault=p.ags_atca.config.get('mode_fault','none'),command_faults=copy.deepcopy(p.ascent_engine.config.get('command_faults',{})))
 phase='prepare';before=snapshot();start=s.sequence;start_cycles={n:state(n)['cycles'] for n in ('LM','AGS')}
 def observe(seconds):
  for _ in range(round(seconds*50)):
   lm=state('LM');ags=state('AGS');prior=snapshot();advance(.02)
   rows.append(dict(phase=phase,before=prior,after=snapshot(),original_before_cycles=dict(LM=lm['cycles'],AGS=ags['cycles']),input30=lm['channel30'],input31=lm['input31'],output16=ags['ports'][16],sequence=s.sequence))
 def crew(armed):
  word=(state('LM')['channel30']|0o1000)&~0o10
  word=(word&~4) if armed else (word|4)
  s.command('LM','input',0o30,word);events.append(dict(seconds=p.elapsed,event='arm' if armed else 'disarm',channel30=word))
 def segment(name,seconds,expected):
  nonlocal phase
  phase=name;observe(seconds)
  if p.engine is not expected:raise ValueError('Unexpected powered-mode result '+name)
  events.append(dict(seconds=p.elapsed,event=name,engine=p.engine,port16=state('AGS')['ports'][16]))
 s.advance=observe
 try:
  s.mode(10000,16384);p.ags_atca.config['mode_control']='auto';crew(True);s.command('LM','input',0o31,0o77777&~0o100)
  phase='original-ignition'
  for _ in range(1000):
   observe(.02)
   if p.engine:break
  else:raise ValueError('Original post-erasure ignition did not occur')
  segment('nominal-powered',.5,True)
  p.ascent_engine.config['command_faults']={'on':'stuck_deasserted'};segment('maintained-on-through-open',.2,True)
  p.ascent_engine.config['command_faults']={'off':'stuck_asserted'};segment('off-contact-dominates',.2,False)
  crew(False);p.ascent_engine.config['command_faults']={};segment('disarmed-repair',.2,False)
  crew(True);segment('healthy-rearm',.2,True)
  p.ags_atca.config['mode_control']='attitude_hold';segment('hold-inhibits',.2,False)
  crew(False);p.ags_atca.config['mode_fault']='stuck_auto';segment('stuck-auto-disarmed',.2,False)
  crew(True);segment('stuck-auto-ignition',.2,True)
  crew(False);segment('independent-disarm',.2,False)
  p.ags_atca.config.update(mode_control='auto',mode_fault='stuck_attitude_hold');crew(True);segment('stuck-hold-inhibits',.2,False)
  p.ags_atca.config['mode_fault']='none';p.ascent_engine.config['command_faults']={'on':'stuck_deasserted'};segment('on-open-inhibits',.2,False)
  p.ascent_engine.config['command_faults']={};segment('on-repaired',.2,True)
  p.ascent_engine.config['command_faults']={'off':'stuck_deasserted'};phase='original-inertial-cutoff';s.mode(0,0)
  segment('off-open-maintains',.2,True)
  crew(False);segment('off-open-disarm',.2,False)
  p.ascent_engine.config['command_faults']={};p.ags_atca.config['mode_control']='attitude_hold'
  s.command('LM','input',0o30,(state('LM')['channel30']|0o14)&~0o1000);s.command('LM','input',0o31,0o37777)
  segment('disarmed-pgns-return',2.,False)
  return dict(passed=True,navigation=dict(epoch_words=[s.memory(0o377),s.memory(0o353)],position_words=[s.memory(n) for n in range(0o340,0o343)],velocity_words=[s.memory(n) for n in range(0o360,0o363)],reference_words=state('LM')['pgns_initialization']['reference_matrix']),original_before_cycles=start_cycles,original_after_cycles={n:state(n)['cycles'] for n in ('LM','AGS')},before=before,after=snapshot(),rows=rows,events=events,sequence_before=start,sequence_after=s.sequence,attachment_epoch=epoch,main_direction=p.main_direction[:],isp_s=p.ascent_engine.config['isp_s'],thrust_n=p.ascent_engine.config['thrust_n'],full_mission_validated=False)
 finally:
  # Any failed qualification ends with the physical crew disarm selected.
  word=state('LM')['channel30']|0o14;s.command('LM','input',0o30,word)
  s.advance=advance
