"""Boundary fault qualification; no elapsed-time fault dynamics claim."""
import copy
from guidance_recovery_gate import assess
from guidance_hardware_contacts import healthy
CASES={}
for kind in ('stuck_on','stuck_off'):
 for bank in range(2):
  for bit in range(8):
   mask=[0,0];mask[bank]=1<<bit;CASES[f'{kind}-{bank+5}-{bit+1}']=dict(output_faults={kind:mask})
for mode in ('stuck_auto','stuck_attitude_hold'):CASES[mode]=dict(mode_fault=mode)
for bit in range(8):CASES[f'crew-{bit+1}']=dict(crew_channel32=0o77777&~(1<<bit))
CASES['rcs-disabled']=dict(rcs_enabled=False)
def probe(plant,state,command,proof=None):
 if not healthy(plant.ags_atca.config):raise ValueError('Qualification must begin with healthy contacts')
 original=copy.deepcopy(plant.ags_atca.config);original_enabled=plant.rcs.enabled;original_crew=state('LM')['channel32'];rows=[]
 try:
  for name,fault in CASES.items():
   plant.ags_atca.config=copy.deepcopy(original)
   if 'crew_channel32' in fault:command('LM','input',0o32,fault['crew_channel32'])
   elif 'rcs_enabled' in fault:plant.rcs.enabled=fault['rcs_enabled']
   else:plant.ags_atca.config.update(copy.deepcopy(fault))
   crew=state('LM')['channel32']
   before=plant.snapshot();cycles={n:state(n)['cycles'] for n in ('LM','AGS')}
   try:plant.recover_guidance_sensors(.02,crew_channel32=crew,crew_contacts={k:state('LM')[k] for k in ('channel30','channel32','input31')} if plant.guidance_quarantine.get('attached_outage') else None)
   except ValueError:sensor_blocked=True
   else:sensor_blocked=False
   sensor_unchanged=plant.snapshot()==before
   gate=None;connect_blocked=None
   if proof is not None:
    candidate=copy.deepcopy(proof);candidate['lm']=state('LM');gate=assess(plant,candidate)
    try:plant.reconnect_guidance(candidate)
    except ValueError:connect_blocked=True
    else:connect_blocked=False
   after=plant.snapshot();now={n:state(n)['cycles'] for n in cycles}
   row=dict(case=name,phase='before-power' if proof is None else 'before-connect',fault=fault,crew_readback=crew,rcs_enabled=plant.rcs.enabled,seconds=plant.elapsed,powered=plant.ags_atca.config['powered'],sensor_recovery_rejected=sensor_blocked,sensor_unchanged=sensor_unchanged,reconnection_rejected=connect_blocked,gate=gate,unchanged=before==after,original_before=cycles,original_after=now)
   rows.append(row)
   if not sensor_blocked or not sensor_unchanged or before!=after or cycles!=now or (proof is not None and (not connect_blocked or gate['passed'])):raise ValueError('Hardware contact fault was not safely blocked: '+name)
   plant.rcs.enabled=original_enabled
   if crew!=original_crew:command('LM','input',0o32,original_crew)
 finally:
  plant.ags_atca.config=original;plant.rcs.enabled=original_enabled
  if state('LM')['channel32']!=original_crew:command('LM','input',0o32,original_crew)
 return rows
