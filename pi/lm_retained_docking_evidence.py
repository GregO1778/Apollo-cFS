"""Strict retained-ascent docking audit and native/cFS comparison."""
import copy,math
from cm_approach_parity import machine_state
from lm_powered_acceptance import assess_ascent

def assess(flight):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  a=flight['continuation'];p=a['end'];t=a['target'];j=a['joint'];records=a['records'];start=a['start'];link=records['active_lm']['link']
  need(assess_ascent(flight)['passed'],'Original P12 endpoint failed')
  need(a['passed'] and all(a['checks'].values()) and all(a['retained_handoff_checks'].values()),'Execution or retained-vehicle check failed')
  need(a['initial_cm_state_load']['passed'],'Initial original P27 navigation load failed')
  need(j['phase']=='hard_docked' and len(j['ring_latches'])==12 and all(j['ring_latches']) and not j['fault'],'Healthy twelve-latch dock absent')
  events=j['events'];need([e['name'] for e in events]==['probe_capture','crew_retract','twelve_ring_latches_engaged'],'Physical capture sequence changed')
  need(all(events[0]['contact_checks'].values()),'Capture outside physical envelope')
  need(abs(math.dist(p['position_m'],t['position_m'])-5.)<.02 and math.dist(p['velocity_m_s'],t['velocity_m_s'])<.01,'Dock geometry or relative velocity failed')
  need(p['seconds']==t['seconds'] and p['seconds']>start['seconds']>flight['mission_context']['vehicle_seconds'],'Mission clock continuity failed')
  need(-1e-7<=p['seconds']-link['boundaries']*.02-flight['mission_context']['vehicle_seconds']<=1.0001,'Physical flight-link duration inconsistent with retained ascent')
  need(not link['fault'] and link['cm_cycles']==link['lm_cycles'],'Computer clocks or link failed')
  need(not p['fault'] and p['rcs']['fuel_kg']>=50 and min(p['sps']['fuel_kg'],p['sps']['oxidizer_kg'])>100 and not p['sps']['command'],'CM inventory or propulsion failed')
  need(t['fuel_kg']==flight['vehicle']['fuel_kg'] and not t['engine_on'] and t['rcs']['fuel_kg']>0,'Retained LM APS inventory or coast failed')
  spent=p['rcs']['burned_kg']-start['rcs']['burned_kg']+p['sps']['burned_kg']-start['sps']['burned_kg'];need(abs(start['mass_kg']-p['mass_kg']-spent)<1e-6,'CM mass conservation failed')
  for name in ('departure','arrival_braking'):
   m=records[name];need(m['passed'] and all(m['checks'].values()),name+' original maneuver failed')
  need(records['midcourse']['passed'],'Midcourse failed')
  if 'post_docking_departure' in a:
   d=a['post_docking_departure'];need(d['passed'] and bool(d['checks']) and all(v is True for v in d['checks'].values()),'Post-docking departure failed')
   need(d['before']['cm']==p and d['before']['lm']==t,'Post-docking bodies were replaced')
   x,y=d['after']['cm'],d['after']['lm'];need(x['seconds']==y['seconds'] and x['seconds']>p['seconds'],'Post-docking clock discontinuity')
   need(d['joint']['phase']=='released' and not any(d['joint']['ring_latches']) and math.dist(x['position_m'],y['position_m'])>=200,'Physical withdrawal incomplete')
   need(y['fuel_kg']==t['fuel_kg'] and x['sps']['fuel_kg']==p['sps']['fuel_kg'] and x['sps']['oxidizer_kg']==p['sps']['oxidizer_kg'],'Withdrawal changed main-engine inventories')
   need(abs((p['mass_kg']-x['mass_kg'])-(x['rcs']['burned_kg']-p['rcs']['burned_kg']))<1e-6,'Withdrawal mass conservation failed')
  settle=records['hard_dock_settling'];need(settle['channel31']==0o37777 and abs(settle['end_seconds']-settle['start_seconds']-10.)<1e-5,'Neutral settling interval missing')
 except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,historical_trajectory_validated=False)

def backup_observation_scope(native,actual):
 """Keep a missing native backup engine explicit, never equate active outputs.

 The retained P12 reference owns only CM/LM. Its all-ones inactive placeholder
 is not FP8 telemetry. cFS owns a live FP8 even on a fixed PGNS-only flight.
 Only that unused observation may differ; all physical/navigation data and
 active AGS/provider output words still require exact equality.
 """
 observations=[];inactive=False
 try:
  def links(f):
   c=f['continuation'];rows=[c['records']['active_lm']['link']]
   if 'post_docking_departure' in c:rows += [c['post_docking_departure'][phase]['link'] for phase in ('before','after')]
   return rows
  left,right=links(native),links(actual)
  if len(left)!=len(right):raise ValueError('Matching backup observation boundaries required')
  sources={x['ags_control_sample']['source'] for x in left}
  if len(sources)!=1 or not sources <= {'inactive native fallback','native FP8','native provider'}:raise ValueError('Known consistent native backup source required')
  inactive=sources=={'inactive native fallback'}
  for n,a in zip(left,right):
   x,y=n['ags_control_sample'],a['ags_control_sample']
   if n['backend']!='native' or a['backend']!='cfs' or a['ags_feedback_connected'] is not True or y['source']!='cfs':raise ValueError('Native reference and live cFS backup observation required')
   for sample in (x,y):
    if type(sample['discretes']) is not int or not 0<=sample['discretes']<=0o777777:raise ValueError('Valid 18-bit backup observation required')
   observations.append(dict(seconds=x['seconds'],native_source=x['source'],native_discretes=x['discretes'],cfs_discretes=y['discretes']))
   if inactive and (x['discretes']!=0o777777 or n['backend']!='native' or n['ags_feedback_connected'] is not False or n['ags_cycles'] is not None or n['navigation'] is not None or a['navigation'] is not None):raise ValueError('An inactive placeholder cannot stand for an owned or navigation-coupled AGS')
  if inactive:
   for f in (native,actual):
    c=f['continuation'];bodies=[f['vehicle'],c['target']]
    if 'post_docking_departure' in c:bodies += [c['post_docking_departure'][phase]['lm'] for phase in ('before','after')]
    for body in bodies:
     cfg=body['configuration'];engine=body['ascent_engine']
     if cfg!=f['vehicle']['configuration'] or cfg['main_engine_control']!='pgns' or cfg['ascent_engine']['control']!='pgns' or body['main_engine_control']!='pgns' or engine['control']!='pgns' or engine['authority']!='pgns':raise ValueError('Fixed PGNS-only actuator authority required')
     if any(cfg.get(k) is not None or body.get(k) is not None for k in ('ags_atca','ces_sequence')):raise ValueError('Backup actuator/sequencer behavior requires a real native AGS reference')
  return dict(valid=True,inactive_native_reference=inactive,original_ags_output_parity_available=sources=={'native FP8'},observations=observations,limitation='Native reference has no original AGS; unused live cFS backup outputs are preserved but not compared as FP8 parity' if inactive else None)
 except (KeyError,TypeError,ValueError) as exc:
  return dict(valid=False,inactive_native_reference=inactive,original_ags_output_parity_available=False,observations=observations,error=str(exc))


def compare(native,actual):
 from evidence_encoding import value
 native,actual=value(native),value(actual)
 checks={k:native[k]==actual[k] for k in ('trace','vehicle','acceptance','mission_context')}
 scope=backup_observation_scope(native,actual);checks['backup_observation_scope']=scope['valid']
 a=copy.deepcopy(native['continuation']);b=copy.deepcopy(actual['continuation'])
 for report in (a,b):
  for name in ('departure','arrival_braking'):report['records'][name]['original_cutoff_state']=machine_state(report['records'][name]['original_cutoff_state'])
  if 'post_docking_departure' in report:
   for phase in ('before','after'):
    link=report['post_docking_departure'][phase]['link'];link.pop('backend');link.pop('ags_feedback_connected');link['ags_control_sample'].pop('source')
    if scope['valid'] and scope['inactive_native_reference']:link['ags_control_sample'].pop('discretes')
  active=report['records']['active_lm'];active['state']=machine_state(active['state'])
  link=active['link'];link.pop('backend');link.pop('ags_feedback_connected');link['ags_control_sample'].pop('source')
  if scope['valid'] and scope['inactive_native_reference']:link['ags_control_sample'].pop('discretes')
 checks.update({f'continuation.{k}':k in b and v==b[k] for k,v in a.items()});checks['complete_continuation_fields']=a.keys()==b.keys()
 link=actual['continuation']['records']['active_lm']['link'];checks['live_cfs_link']=link['backend']=='cfs' and link['ags_feedback_connected'] is True
 return checks

