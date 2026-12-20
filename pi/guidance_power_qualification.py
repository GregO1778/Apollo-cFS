"""Zero-duration EPS fault injections at isolated recovery boundaries."""
import copy
from guidance_recovery_gate import assess
CASES=('off','failed','tripped','undervoltage','empty','overcurrent','partial-step-reserve','endpoint-empty')

def inject(services,name,*,supply_name='ascent'):
 s=services.supplies[supply_name];load=services.config['load_a']
 if name=='off':s['powered']=False
 elif name=='failed':s['failed']=True
 elif name=='tripped':s['tripped']=True
 elif name=='undervoltage':s['voltage_v']=services.config['minimum_voltage_v']-.01
 elif name=='empty':s['used_ah']=s['capacity_ah']
 elif name=='overcurrent':s['overcurrent_a']=load/2
 elif name=='partial-step-reserve':s['capacity_ah']=s['used_ah']+.01*load/3600
 elif name=='endpoint-empty':s['capacity_ah']=s['used_ah']+.02*load/3600
 else:raise ValueError('Unknown supply fault')

def probe(plant,state,proof=None):
 original=copy.deepcopy(plant.flight_services.supplies);rows=[]
 supply_name='ascent' if plant.flight_services.transferred else 'descent'
 try:
  for name in CASES:
   plant.flight_services.supplies=copy.deepcopy(original);inject(plant.flight_services,name,supply_name=supply_name)
   before=copy.deepcopy(plant.snapshot());cycles={n:state(n)['cycles'] for n in ('LM','AGS')}
   try:plant.recover_guidance_sensors(.02,crew_channel32=state('LM')['channel32'],crew_contacts={k:state('LM')[k] for k in ('channel30','channel32','input31')} if plant.guidance_quarantine.get('attached_outage') else None)
   except ValueError:blocked=True
   else:blocked=False
   gate=None;rejected=None
   if proof is not None:
    gate=assess(plant,proof)
    try:plant.reconnect_guidance(proof)
    except ValueError:rejected=True
    else:rejected=False
   now={n:state(n)['cycles'] for n in cycles}
   row=dict(**({'supply_name':supply_name} if plant.guidance_quarantine.get('attached_outage') else {}),case=name,phase='before-power' if proof is None else 'before-connect',seconds=plant.elapsed,
    supply=copy.deepcopy(plant.flight_services.supplies[supply_name]),load_a=plant.flight_services.config['load_a'],
    minimum_voltage_v=plant.flight_services.config['minimum_voltage_v'],sensor_rejected=blocked,
    reconnect_rejected=rejected,gate=gate,unchanged=before==plant.snapshot(),original_before=cycles,original_after=now)
   rows.append(row)
   if not blocked or not row['unchanged'] or cycles!=now or (proof is not None and (not rejected or gate['passed'])):raise ValueError('Unsafe power recovery: '+name)
 finally:plant.flight_services.supplies=original
 return rows
