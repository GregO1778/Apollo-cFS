"""Continuous powered abort, outage, sensor/navigation recovery and guarded return.

Explicit engineering model: mechanical stable member retained across a three-
second default guidance outage; centered manual-rate ATCA after supply restoration.
"""
import copy,math
from ags_retained_recovery import RecoverySession
from guidance_sensor_recovery import Delivery,GROUPS
from ags_qualified_initialization import Session,MATRIX_ADDRESSES
from ags_powered_abort import execute as abort
from agc_clock_initialization import apply_clock_increment
from agc_p27 import apply_physical_state
from agc_state_units import decode_arithmetic
from original_runtime import decode_dsky
from reference_frames import gimbal_angles
from v47_navigation import assess_transfer
from v47_cfs_acceptance import signed18
from guidance_recovery_gate import assess
from ags_ces_contacts import feedback as ces_feedback
from guidance_outage_clock import plan as outage_clock,retained_offset

class Lm:
 program='Luminary210'
 def __init__(self,s):self.s=s
 def command(self,c):
  name=c['command']
  if name=='key':self.s.key(c['key'])
  elif name=='step':self.s.advance(c['seconds'])
  elif name=='memory':
   a=c.get('bank',0)*0o400+c['address']
   v=self.s.bridge.command('LM','memory_read',a)['input_read'] if self.s.bridge else self.s.computers['LM'].lib.cpu_memory(a//0o400,a%0o400)
   return dict(value=v)
  elif name!='state':raise ValueError('Unsupported recovery interface')
  state=copy.deepcopy(self.s.bridge.states['LM']['state']) if self.s.bridge else self.s.computers['LM'].status()
  state['dsky']=decode_dsky(state['relays']);state['kind']='agc';return state

def resume(s,plant,initial,epoch,trace,*,outage_seconds=3.,sensor_interruption=None,qualify_hardware=False,supply_faults=(),guard_gimbals=False,voltage_transient=False,attached_outage=False):
 if type(attached_outage) is not bool or attached_outage and (plant.propulsion_detached or plant.staging_sequence is None or supply_faults or voltage_transient):raise ValueError('Attached recovery requires its own configured attached vehicle and supply episode')
 if type(voltage_transient) is not bool or voltage_transient and (supply_faults or outage_seconds!=3.):raise ValueError('Voltage transient requires its separate three-second case')
 if sensor_interruption is not None and sensor_interruption not in GROUPS:raise ValueError("Unknown sensor interruption")
 if type(guard_gimbals) is not bool:raise ValueError('Boolean gimbal guard selection required')
 if type(qualify_hardware) is not bool:raise ValueError("Boolean hardware qualification selection required")
 from guidance_persistent_supply import FaultEpisode
 FaultEpisode.validate(supply_faults)
 clock_plan=outage_clock(outage_seconds)
 prior_offset=retained_offset(getattr(plant,'guidance_recovery_history',[]))
 k_plan=outage_clock(round((prior_offset+clock_plan['seconds'])*50)/50)
 def state(name):return copy.deepcopy(s.bridge.states[name]['state']) if s.bridge else s.computers[name].status()
 # Disarm and release crew controls at the quiet original-controlled boundary.
 lm=state('LM');s.command('LM','input',0o30,lm['channel30']|(0o1014 if attached_outage else 0o14));s.command('LM','input',0o31,0o37777)
 pre=plant.snapshot();cycles={n:state(n)['cycles'] for n in ('LM','AGS')};sequence=s.sequence
 plant.isolate_guidance_power(allow_attached=attached_outage);off=[]
 supply_episode=FaultEpisode(plant,supply_faults,state) if supply_faults else None
 from guidance_transient_episode import Episode
 transient=Episode(plant,state) if voltage_transient else None
 for i in range(clock_plan['ticks']):
  if transient:transient.before_step(i)
  if supply_episode and i%10==0:supply_episode.attempt()
  lm=state('LM');physical={k:lm[k] for k in ('channel30','channel32','input31')}
  plant.coast_without_guidance(.02,crew_contacts=physical if attached_outage else None)
  if transient:transient.after_step()
  if i%10==9 or i==clock_plan['ticks']-1:off.append(plant.snapshot())
 assert s.sequence==sequence and cycles=={n:state(n)['cycles'] for n in cycles}
 held_cycles={n:state(n)['cycles'] for n in cycles}
 if supply_episode:supply_episode.attempt();supply_episode.repair()
 plant.restore_quarantined_supply()
 try:reset=s.reset(('LM','AGS'))
 except ValueError:
  lost=tuple(r['computer'] for r in getattr(s,'reset_retention',[]) if not r['assessment']['passed'])
  if lost:plant.declare_guidance_core_loss(lost)
  raise
 hardware_checks=[];power_checks=[]
 if qualify_hardware:
  from guidance_hardware_qualification import probe
  hardware_checks.extend(probe(plant,state,s.command))
  from guidance_power_qualification import probe as power_probe
  power_checks.extend(power_probe(plant,state))
 original_advance=s.advance;s.freefall=False;rows=[];control_steps=[];sensor_samples=0;last_sensor=None;connected=False
 delivery=Delivery();receipts=[];interrupted=None;blocked=[]
 def feedback(signal):
  nonlocal sensor_samples,last_sensor
  lm=state('LM');ags=state('AGS');cdu=lm.get('cdu',lm.get('sensors',{}).get('cdu'));angles=ags.get('angle_inputs',ags.get('input_ports',[])[:3]);desired=gimbal_angles(plant.attitude,plant.stable);quantum=2*math.pi/32768
  changes=[]
  for i,angle in enumerate(desired):
   goal=angle/quantum;delta=(goal-cdu[i]+16384)%32768-16384;count=max(-64,min(64,math.trunc(delta+math.copysign(1e-9,delta))))
   if lm['channel12']&0o20 or interrupted=='cdu':count=0
   for _ in range(abs(count)):
    if s.bridge:s.bridge.command('LM','pulse',0o32+i,0o21 if count>0 else 0o23)
    else:s.computers['LM'].lib.cpu_pulse(0o32+i,0o21 if count>0 else 0o23)
   ai=(1,0,2)[i];goal_ags=(cdu[i]+count)%32768;ac=angles[ai]//4;ad=(goal_ags-ac+16384)%32768-16384;ad=max(-64,min(64,ad))
   if ad and interrupted!='cdu':s.command('AGS','ags_packet',ai,ad&0o777777)
   changes.append(count)
  for i,count in enumerate(signal['pipa'] if interrupted!='pipa' else (0,0,0)):
   if s.bridge:
    while count:
     batch=max(-1000,min(1000,count));s.bridge.command('LM','pipa_batch',0o37+i,batch);count-=batch
   else:
    for _ in range(abs(count)):s.computers['LM'].lib.cpu_pulse(0o37+i,0 if count>=0 else 2)
  for channel,count in zip((0o14,0o15,0o16),signal['asa']):
   if count and interrupted!='asa':s.command('AGS','ags_packet',channel,count&0o777777)
  for channel,count in zip((0o13,0o11,0o12),signal['asa_gyro']):
   if interrupted!='asa_gyro':s.command('AGS','ags_packet',channel,count)
  delivered={k:k!=interrupted for k in GROUPS};delivery.observe(plant.elapsed,delivered)
  receipts.append(dict(seconds=plant.elapsed,delivered=delivered,streams=delivery.snapshot()))
  last_sensor=dict(seconds=plant.elapsed,changes=changes,signal=signal)
 def advance(seconds):
  nonlocal sensor_samples
  for _ in range(round(seconds*50)):
   lm=state('LM');ags=state('AGS')
   if connected:prior_physical=dict(seconds=plant.elapsed,position=plant.position[:],velocity=plant.velocity[:],attitude=plant.attitude[:],mass=plant.dry+plant.attached+plant.fuel+plant.rcs.fuel)
   signal=plant.step(.02,ags['ports'][16],dict(lm,ags_ports=ags['ports'])) if connected else plant.recover_guidance_sensors(.02,crew_channel32=lm['channel32'],crew_contacts={k:lm[k] for k in ('channel30','channel32','input31')} if attached_outage else None)
   if connected:control_steps.append(dict(before=prior_physical,seconds=plant.elapsed,position=plant.position[:],velocity=plant.velocity[:],attitude=plant.attitude[:],mass=plant.dry+plant.attached+plant.fuel+plant.rcs.fuel,force_body_n=plant.rcs.last_force[:],crew_input31=lm['input31']))
   feedback(signal)
   ags=state('AGS');prior=ags.get('discrete_inputs',ags.get('input_ports',[0]*5)[4]);value=ces_feedback(prior,lm,signal['engine_on'],plant.propulsion_detached,plant.ags_atca.mode)
   if value!=prior:s.command('AGS','input',4,value)
   original_advance(.02)
   lm=state('LM');ags=state('AGS');cdu=lm.get('cdu',lm.get('sensors',{}).get('cdu'));angles=ags.get('angle_inputs',ags.get('input_ports',[])[:3]);g=gimbal_angles(plant.attitude,plant.stable)
   good=interrupted is None and not lm['channel12']&0o20 and all(abs((g[i]/(2*math.pi/32768)-cdu[i]+16384)%32768-16384)<=1.01 and angles[(1,0,2)[i]]==((cdu[i]*4)&0o377774) for i in range(3))
   sensor_samples=sensor_samples+1 if good else 0
   if s.sequence%50==0:rows.append(dict(sequence=s.sequence,vehicle=plant.snapshot(),sensor_samples=sensor_samples))
 s.advance=advance
 try:
  s.advance(2)
  for key in ('RSET','VERB','3','4','ENTER','VERB','3','7','ENTER','0','0','ENTER'):s.key(key)
  lm=Lm(s);clock=apply_clock_increment(lm,clock_plan['centiseconds'])
  load_epoch=physical_load=loaded=transfer=alignment=k_display=None
  clock_observations=[];v47_dialogue=[]
  def refresh_navigation():
   nonlocal load_epoch,physical_load,loaded,transfer,alignment,k_display,k_plan,clock_observations,v47_dialogue
   if loaded is not None:
    for key in ('RSET','VERB','3','4','ENTER','VERB','3','7','ENTER','0','0','ENTER'):s.key(key)
   words=initial['initialization']['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
   rotation=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
   load_epoch=epoch+plant.elapsed;physical_load=plant.snapshot()
   inertial=[sum(rotation[j][i]*v[j] for j in range(3)) for v in (plant.position,plant.velocity) for i in range(3)]
   loaded=apply_physical_state(lm,'LM',inertial[:3],inertial[3:],load_epoch)
   s.begin_navigation_observation()
   for contact in (0o757777,0o777777):s.command('AGS','input',5,contact);s.advance(1.1)
   s.command('AGS','deda_buffer',0o414,10000);s.advance(3)
   def clock_sample():return dict(physical_seconds=plant.elapsed,sequence=s.sequence,words=[s.memory(0o377),s.memory(0o353)])
   clock_observations=[];previous_clock=clock_sample()
   # FP8 TIMEA advances TA1 by two seconds per navigation cycle. Observe
   # transitions, not an arbitrary sample phase within that held interval.
   for _ in range(220):
    s.advance(.02);current_clock=clock_sample()
    if current_clock['words'][0]!=previous_clock['words'][0]:
     clock_observations.append(dict(current_clock,prior=previous_clock))
     if len(clock_observations)==2:break
    previous_clock=current_clock
   if len(clock_observations)!=2:raise ValueError('Original navigation clock did not complete two transitions')
   from ags_recovery_clock import correction
   k_plan=correction(clock_observations,round((prior_offset+clock_plan['seconds'])*50)/50,epoch)
   from v47_recovery_dialogue import enter,readback
   prompt=enter(s,lambda:lm.command(dict(command='state'))['dsky'])
   v47_dialogue.append(dict(prompt=prompt))
   # V47's K factor maps the uninterrupted AEA execution clock to the
   # corrected mission clock. Original AGS time entry resolves only 0.1 min.
   for key in k_plan['keys']:s.key({'V':'VERB','E':'ENTER'}.get(key,key))
   k_display=readback(s,lambda:lm.command(dict(command='state'))['dsky'],k_plan['registers'])
   v47_dialogue[-1]['clock_readback']=k_display
   s.command('LM','input',0o32,0o57777);s.advance(.2);s.command('LM','input',0o32,0o77777)
   transfer_started=s.sequence
   for _ in range(3000):
    completed=lm.command(dict(command='state'))['dsky']
    if completed['verb']=='50' and completed['noun']=='16':
     transfer=assess_transfer(dict(passed=True,receiver_history=s.history))
     if transfer['passed'] and transfer['data_consumed']:break
    s.advance(.02)
   else:raise ValueError('Original V47 transmission/receiver completion unavailable')
   v47_dialogue[-1].update(completion_prompt=completed,transfer_started_sequence=transfer_started,transfer_completed_sequence=s.sequence)
   s.key('ENTER');v47_dialogue[-1]['acknowledged_sequence']=s.sequence
   alignment=s.align_after_reset();s.advance(2)
  refresh_navigation()
  def make_proof():
   nav_epoch=signed18(s.memory(0o377))*2+(s.memory(0o353)&0o377777)/65536
   nav=[signed18(s.memory(a))*64*.3048 for a in range(0o340,0o343)]+[signed18(s.memory(a))/16*.3048 for a in range(0o360,0o363)]
   ags=state('AGS');proof=dict(ags_clock_observations=clock_observations,seconds=plant.elapsed,sensor_delivery=delivery.snapshot(),sensor_samples=sensor_samples,lm=state('LM'),ags_angles=ags.get('angle_inputs',ags.get('input_ports',[])[:3]),ags_mode=s.memory(0o400),transfer=transfer,reset_sequence=reset,matrix=[signed18(s.memory(a))/65536 for a in MATRIX_ADDRESSES],attachment_epoch=epoch,load_epoch=load_epoch,navigation_epoch=nav_epoch,navigation_state=nav,ags_k_seconds=k_plan['seconds'],k_display=k_display)
   return proof
  fresh_boundary=None
  if sensor_interruption is not None:
   def reject_attempt(label):
    candidate=make_proof();before=plant.snapshot();assessment=assess(plant,candidate)
    try:plant.reconnect_guidance(candidate)
    except ValueError:rejected=True
    else:rejected=False
    unchanged=before==plant.snapshot()
    blocked.append(dict(label=label,proof=candidate,assessment=assessment,rejected=rejected,unchanged=unchanged))
    if not rejected or not unchanged or assessment['passed']:raise ValueError('Sensor loss did not block reconnection')
   interrupted=sensor_interruption;s.advance(.2);reject_attempt('interrupted')
   interrupted=None;s.advance(.98);reject_attempt('49-fresh-samples')
   s.advance(.02)
   boundary=make_proof();boundary_assessment=assess(plant,boundary)
   fresh_boundary=dict(proof=boundary,assessment=boundary_assessment)
   if not boundary_assessment['passed']:reject_attempt('navigation-requalification')
   refresh_navigation()
  proof=make_proof()
  if qualify_hardware:
   hardware_checks.extend(probe(plant,state,s.command,proof))
   power_checks.extend(power_probe(plant,state,proof))
  acceptance=assess(plant,proof);before_connect=plant.snapshot();gimbal_maneuver=None
  if acceptance['passed']:
   plant.reconnect_guidance(proof);connected=True;s.advance(2)
   if guard_gimbals:
    from ags_gimbal_avoidance import maneuver
    gimbal_maneuver=maneuver(plant,s,state)
   # Crew releases centered manual RHC; original AGS attitude outputs take over.
   s.command('LM','input',0o31,0o77777);s.advance(30)
  return dict(**({'attached_recovery':True} if attached_outage else {}),voltage_transient=transient.result() if transient else None,reset_retention=s.reset_retention,gimbal_maneuver=gimbal_maneuver,v47_dialogue=v47_dialogue,supply_fault_episode=supply_episode.result() if supply_episode else None,power_recovery_checks=power_checks,hardware_contact_checks=hardware_checks,sensor_fresh_boundary=fresh_boundary,sensor_interruption=sensor_interruption,sensor_delivery_receipts=receipts,blocked_reconnections=blocked,outage_duration_s=clock_plan['seconds'],cumulative_outage_s=round((prior_offset+clock_plan['seconds'])*50)/50,control_steps=control_steps,original_before_cycles=cycles,original_after_outage_cycles=held_cycles,sensor_packets_during_outage=0,post_reconnection_s=len(control_steps)/50,passed=acceptance['passed'] and not plant.engine,acceptance=acceptance,proof=proof,initialization=initial,pre_outage=pre,outage=off,clock=clock,physical_load=physical_load,load=loaded,alignment=alignment,transfer=transfer,before_connect=before_connect,final=plant.snapshot(),samples=rows,sequence_before=sequence,sequence_after=s.sequence,attachment_epoch=epoch,sensor_last=last_sensor,physical_sensor_model='Retained mechanical stable member; powered sensor pulses and centered manual-rate ATCA; engineering estimates',historical_trajectory_validated=False)
 finally:s.advance=original_advance

def execute(bridge=None,*,outage_seconds=3.,sensor_interruption=None,qualify_hardware=False,supply_faults=(),guard_gimbals=False,voltage_transient=False):
 from guidance_persistent_supply import FaultEpisode
 FaultEpisode.validate(supply_faults)
 outage_clock(outage_seconds)
 if type(guard_gimbals) is not bool:raise ValueError('Boolean gimbal guard selection required')
 if type(qualify_hardware) is not bool:raise ValueError("Boolean hardware qualification selection required")
 if type(voltage_transient) is not bool or voltage_transient and (supply_faults or outage_seconds!=3.):raise ValueError('Voltage transient requires its separate three-second case')
 if sensor_interruption is not None and sensor_interruption not in GROUPS:raise ValueError("Unknown sensor interruption")
 s=RecoverySession(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization=initial)
 from guidance_voltage import estimate as voltage_estimate
 return abort(s,initial,duration=90,guidance_voltage=voltage_estimate() if voltage_transient else None,recovery=lambda *args:resume(*args,outage_seconds=outage_seconds,sensor_interruption=sensor_interruption,qualify_hardware=qualify_hardware,supply_faults=supply_faults,guard_gimbals=guard_gimbals,voltage_transient=voltage_transient))
