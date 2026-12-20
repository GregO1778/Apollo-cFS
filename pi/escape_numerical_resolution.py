"""Compare fixed-clock escape refinements without equating consistency to flight success."""
import copy,math

def assess(cases,limits):
 required={'position_m','velocity_m_s','rate_rad_s','attitude_rad','impact_time_s'}
 if set(limits)!=required or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in limits.values()):raise ValueError('Positive finite numerical limits required')
 if not isinstance(cases,list) or len(cases)<3:raise ValueError('At least three refinements required')
 failures=[];prepared=[]
 for case in cases:
  config=copy.deepcopy(case['configuration']);step=config['escape'].pop('integration_step_s');run=case['run']
  if type(step) not in (int,float) or not math.isfinite(step) or step<=0:raise ValueError('Positive integration step required')
  bodies=[b for b in run['plant']['released_bodies'] if b['name'] in ('CM_ESCAPE','CM_ABORT') and b.get('impact')]
  if len(bodies)!=1:raise ValueError('Exactly one terminal capsule trajectory required')
  impact=bodies[0]['impact']['seconds']
  if type(impact) not in (int,float) or not math.isfinite(impact):raise ValueError('Finite impact time required')
  rows=[]
  for row in run['rows']:
   for key,size in [('position',3),('velocity',3),('rate',3),('attitude',4)]:
    if len(row[key])!=size or any(type(x) not in (int,float) or not math.isfinite(x) for x in row[key]):raise ValueError('Finite sampled state required')
   if abs(math.hypot(*row['attitude'])-1)>1e-8:raise ValueError('Unit quaternion required')
   t=row['seconds']
   if type(t) not in (int,float) or not math.isfinite(t):raise ValueError('Finite sample time required')
   if rows and not 0<t-rows[-1]['seconds']<=.020001:raise ValueError('Ordered samples no more than 20 ms apart required')
   if abs(t-impact)>1e-7:rows.append(row)
  if len(rows)<2:raise ValueError('Insufficient precontact samples')
  release=run['plant']['escape']['release_seconds']
  if not 0<=rows[0]['seconds']-release<=.020001 or not 0<impact-rows[-1]['seconds']<=.020001:raise ValueError('Samples must cover release through contact')
  if type(run['mission']['passed']) is not bool:raise ValueError('Explicit mission outcome required')
  if not run.get('source_sha256'):raise ValueError('Source identities required')
  if not run.get('sources_unchanged'):failures.append('Source changed during execution')
  prepared.append(dict(step=step,config=config,run=run,rows=rows,impact=impact))
 reference=prepared[0]
 for c in prepared[1:]:
  if c['config']!=reference['config']:failures.append('Physical configuration changed')
  if c['run']['plant']['releases']!=reference['run']['plant']['releases']:failures.append('Release state changed')
  if c['run']['source_sha256']!=reference['run']['source_sha256']:failures.append('Compared source identities differ')
 comparisons=[]
 for coarse,fine in zip(prepared,prepared[1:]):
  if not math.isclose(coarse['step'],2*fine['step'],rel_tol=1e-12):failures.append('Expected successive halving of the physical step')
  pairs=list(zip(coarse['rows'],fine['rows']));metrics={k:0. for k in required};metrics['impact_time_s']=abs(coarse['impact']-fine['impact'])
  for a,b in pairs:
   if abs(a['seconds']-b['seconds'])>1e-6:raise ValueError('Sample clocks differ; no interpolation permitted')
   for field,metric in [('position','position_m'),('velocity','velocity_m_s'),('rate','rate_rad_s')]:metrics[metric]=max(metrics[metric],math.dist(a[field],b[field]))
   dot=sum(x*y for x,y in zip(a['attitude'],b['attitude']))/(math.hypot(*a['attitude'])*math.hypot(*b['attitude']));metrics['attitude_rad']=max(metrics['attitude_rad'],2*math.acos(min(1.,abs(dot))))
  comparisons.append(dict(coarse_step_s=coarse['step'],fine_step_s=fine['step'],matched_samples=len(pairs),first_sample_s=pairs[0][0]['seconds'],last_sample_s=pairs[-1][0]['seconds'],maximum_differences=metrics))
 for previous,current in zip(comparisons,comparisons[1:]):
  for k in required:
   if current['maximum_differences'][k]>previous['maximum_differences'][k]+1e-12:failures.append('Refinement did not reduce '+k)
 for k,limit in limits.items():
  if comparisons[-1]['maximum_differences'][k]>limit:failures.append('Finest pair exceeds '+k)
 return dict(numerical_resolution_passed=not failures,mission_passed=all(c['run']['mission']['passed'] for c in prepared),failures=sorted(set(failures)),limits=copy.deepcopy(limits),comparisons=comparisons,scope='Sampled numerical consistency for supplied engineering model only; not continuous error bounds, historical calibration or mission qualification')


def assess_files(config_run_pairs,limits):
 """Verify each run's configuration digest before comparing supplied files."""
 import json,hashlib
 from pathlib import Path
 cases=[];identities=[]
 for config_path,run_path in config_run_pairs:
  config_bytes=Path(config_path).read_bytes();run_bytes=Path(run_path).read_bytes()
  run=json.loads(run_bytes);digest=hashlib.sha256(config_bytes).hexdigest()
  if run.get('configuration_sha256')!=digest:raise ValueError('Run does not match supplied configuration file')
  cases.append(dict(configuration=json.loads(config_bytes),run=run))
  identities.append(dict(configuration_sha256=digest,run_sha256=hashlib.sha256(run_bytes).hexdigest()))
 result=assess(cases,limits);result['evidence_sha256']=identities
 return result
