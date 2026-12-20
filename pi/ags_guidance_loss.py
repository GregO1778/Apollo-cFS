"""Post-ignition supply isolation and physical coast with original CPUs held.

Explicit engineering quarantine, not a hardware power-on/reset emulation.
Restoring supply never implies restored navigation or computer qualification.
"""
import copy,math

def execute(session,plant,epoch,start_cycles,commands,trace):
 def computers():
  if session.bridge:return {n:copy.deepcopy(session.bridge.states[n]['state']) for n in ('LM','AGS')}
  return {n:session.computers[n].status() for n in ('LM','AGS')}
 before=plant.snapshot();initial=computers();sequence=session.sequence
 sent_before=session.bridge.sent if session.bridge else None
 if not plant.propulsion_detached or not plant.ascent_engine.force>0:raise ValueError('Actual separated powered ascent required')
 plant.isolate_guidance_power();rows=[]
 for i in range(150):
  if i==100:plant.restore_quarantined_supply()
  plant.coast_without_guidance(.02)
  if i%10==9:rows.append(plant.snapshot())
 final=plant.snapshot();attempt=copy.deepcopy(final);blocked=False
 try:plant.step(.02,0o775777,dict(channel30=0o1000,channel11=0o10000,channel5=0o77777,channel6=0o77777,channel32=0o77777))
 except ValueError as e:blocked='requalification' in str(e)
 if session.bridge:session.bridge.observe_for_recovery()
 end=computers();checks=dict(original_computers_held=initial==end,no_commands_during_coast=session.bridge is None or session.bridge.sent==sent_before,sequence_held=session.sequence==sequence,physical_time_continues=abs(final['seconds']-before['seconds']-3)<1e-8,position_continues=final['position_m']!=before['position_m'],no_restage=len(final['stage_events'])==len(before['stage_events'])==1,cutoff=final['ascent_engine']['average_thrust_n']==0 and not final['ascent_engine']['maintained_on'],supply_restored_but_navigation_invalid=final['flight_services']['guidance_power_available'] and not final['guidance_quarantine']['navigation_valid'],reconnection_blocked=blocked and plant.snapshot()==attempt)
 return dict(passed=all(checks.values()),case='guidance-power-loss',checks=checks,before=before,coast=rows,final=final,original_before=initial,original_after=end,sequence_before=sequence,sequence_after=session.sequence,attachment_epoch=epoch,start_cycles=start_cycles,commands=commands,pre_loss_trace=trace,sensor_packets_delivered_during_coast=0,gravity_mu_m3_s2=plant.mu,automatic_restart_qualified=False,historical_trajectory_validated=False,scope='Three-second isolated physical coast; original CPUs held, no cold reset or post-restoration navigation qualification')
