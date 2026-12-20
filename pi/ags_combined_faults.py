"""Explicit combined-fault flight scenarios; engineering recovery procedures."""
import copy
CASES={
 'combined-output-on-recovery':'rcs-output-on',
 'combined-output-off-recovery':'rcs-output-off',
 'combined-aps-on-recovery':'aps-on-asserted',
 'combined-aps-off-recovery':'aps-off-open',
 'combined-ces-cancel-feedback':'ces-interrupted-cancelled',
 'combined-ces-fire-feedback':'ces-fire-open',
}
class CombinedFault:
 def __init__(self,name):
  self.name=name;self.base=CASES[name];self.feedback_faults=None;self.rows=[]
 def before(self,i,plant,session,lm,commands):
  if i==380:
   name='abort_stage' if self.base=='ces-interrupted-cancelled' else 'aps_on'
   polarity='stuck_asserted' if self.base.startswith('ces-') else 'stuck_deasserted'
   self.feedback_faults={name:polarity}
   commands.append(dict(seconds=i/50,event='combined_receiving_fault',faults=copy.deepcopy(self.feedback_faults)))
  if self.base.startswith('aps-'):
   if i in (400,455):
    session.command('AGS','input',5,0o757777 if i==400 else 0o777777)
    commands.append(dict(seconds=i/50,event='combined_early_deda_key',asserted=i==400))
   if i==510:
    session.command('AGS','deda_buffer',0o400,0)
    commands.append(dict(seconds=i/50,event='combined_early_deda_hold'))
   if i==660:
    commands.append(dict(seconds=i/50,event='combined_original_hold_readback',word=session.memory(0o400)))
   if i==450:
    contact=lm['channel30']|4
    session.command('LM','input',0o30,contact)
    commands.append(dict(seconds=i/50,event='combined_early_disarm',channel30=contact))
  # Existing output cases physically isolate the failed group at eight seconds.
  # APS cases use the original OFF observation/independent crew disarm first.
  # Recovery restores supply only: no command fault or crew isolation is cleared.
  off,on=(710,730) if self.base.startswith('aps-') else (410,430)
  if self.base!='ces-interrupted-cancelled' and i in (off,on):
   if self.base=='ces-fire-open':plant.ces_power(i==on)
   else:plant.atca_power(i==on)
   commands.append(dict(seconds=i/50,event='combined_supply_restore' if i==on else 'combined_supply_loss',device='ces' if self.base=='ces-fire-open' else 'atca'))
 def record(self,plant,lm,ags,feedback):
  self.rows.append(dict(seconds=plant.elapsed,lm={k:lm[k] for k in ('channel30','channel32','channel11','input31')},ags_output=ags['ports'][16],feedback=copy.deepcopy(feedback),atca=plant.ags_atca.snapshot(),aps=plant.ascent_engine.snapshot(),ces=plant.ces_sequence.snapshot(),rcs=plant.rcs.snapshot(),fuel_kg=plant.fuel,engine_on=feedback['physical_engine_on'],stages=len(plant.stage_events),guidance_power=plant.flight_services.power_available))

