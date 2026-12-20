"""Independent ledger audit for continuous escaped-CM recovery evidence."""
import math


def linear_conservation(record):
 """Keep the 1e-7 physical bound, accounting for floating-point resolution.

 At Saturn scale one double-precision ULP of total momentum exceeds 1e-7.
 Four ULPs cover the recorded products/addition; this is a numerical floor,
 not a relative physical tolerance. Recompute the output from both bodies so
 matching forged before/after ledger values cannot conceal changed velocity.
 """
 def finite_vector(value):
  return isinstance(value,(list,tuple)) and len(value)==3 and all(type(x) in (int,float) and math.isfinite(x) for x in value)
 before=record['linear_momentum_before'];after=record['linear_momentum_after']
 if not finite_vector(before) or not finite_vector(after):return False
 bodies=[record['retained'],record['released']]
 if any(type(b['mass_kg']) not in (int,float) or not math.isfinite(b['mass_kg']) or b['mass_kg']<=0 or not finite_vector(b['velocity_m_s']) for b in bodies):return False
 try:actual=[math.fsum(b['mass_kg']*b['velocity_m_s'][i] for b in bodies) for i in range(3)]
 except (OverflowError,ValueError):return False
 if not finite_vector(actual):return False
 def close(a,b):
  residual=[max(0.,abs(x-y)-4*max(math.ulp(x),math.ulp(y))) for x,y in zip(a,b)]
  return len(a)==len(b)==3 and math.hypot(*residual)<1e-7
 return close(before,after) and close(after,actual)

def assess(plant,*,require_contact=False,require_nominal_recovery=False):
 errors=[]
 def need(ok,reason):
  if not ok:errors.append(reason)
 def finite(x):
  if isinstance(x,float):return math.isfinite(x)
  if isinstance(x,dict):return all(finite(v) for v in x.values())
  if isinstance(x,(list,tuple)):return all(finite(v) for v in x)
  return True
 try:
  need(type(require_nominal_recovery) is bool,'Explicit nominal recovery policy required')
  need(finite(plant),'Nonfinite evidence')
  e=plant['escape'];j=e['tower_jettison'];r=e['recovery'];landing=r['landing'];bodies=plant['released_bodies']
  releases=[x for x in plant['releases'] if x['name']=='CM_ESCAPE'];need(len(releases)==1,'Exactly one actual escape release required')
  release=releases[0];cm=next(x for x in bodies if x['name']=='CM_ABORT');tower=next(x for x in bodies if x['name']=='ESCAPE_TOWER')
  need(not plant['fault'] and e['released'] and j['released'],'Healthy connected escape/tower release required')
  need(len([x for x in bodies if x['name'] in ('CM_ABORT','ESCAPE_TOWER')])==2,'Unique CM and tower bodies required')
  need(release['seconds']==e['release_seconds']<j['record']['seconds']<=r['started_seconds']<=plant['seconds'],'Continuous release/recovery epoch order failed')
  for record in (release['mechanics'],j['record']):
   need(linear_conservation(record),'Release conservation failed: linear_momentum')
   key='angular_momentum_about_original_com'
   need(math.dist(record[key+'_before'],record[key+'_after'])<1e-7,'Release conservation failed: '+key)
  lost=sum(x['mass_kg'] for x in r['released_mass_ledger']);burned=e['burned_kg']+j['motor']['burned_kg']+e.get('pitch_motor',{}).get('burned_kg',0.)
  need(abs(release['mechanics']['released']['mass_kg']-cm['mass_kg']-tower['mass_kg']-lost-burned)<1e-7,'Finite escape inventory failed')
  need(abs(j['record']['retained']['mass_kg']-cm['mass_kg']-lost)<1e-8,'CM recovery mass was replaced')
  need(abs(landing['released_mass_kg']-lost)<1e-8,'Canopy and body release ledgers differ')
  stages=[x['stage'] for x in r['released_mass_ledger']];need(stages in ([],['cover'],['cover','main']),'Duplicate or reordered recovery mass release')
  for row in r['released_mass_ledger']:
   need(row['mass_kg']>0 and j['record']['seconds']<=row['seconds']<=cm['seconds'],'Invalid released recovery mass or epoch')
   need(math.dist(row['linear_momentum_kg_m_s'],[row['mass_kg']*v for v in row['velocity_m_s']])<1e-9,'Released material momentum differs')
  names=[x['name'] for x in landing['events']];need(len(names)==len(set(names)),'Duplicate landing events')
  need(all(a['seconds']<=b['seconds'] for a,b in zip(landing['events'],landing['events'][1:])),'Landing chronology reversed')
  impact=landing['impact'];need(not require_contact or impact is not None,'Terminal contact required')
  if impact is not None:
   need(cm.get('terminal') is True and impact['seconds']==cm['seconds']==cm['impact']['seconds']<=plant['seconds'],'Contact clocks/body termination differ')
   need(impact['position_m']==cm['position_m'] and impact['velocity_inertial_m_s']==cm['velocity_m_s']==cm['impact']['preimpact_velocity_m_s'],'Contact state was replaced')
   need(names[-1]=='water_contact_terminal' and landing['events'][-1]['seconds']==cm['seconds'],'Terminal contact event missing')
  else:need(abs(cm['seconds']-plant['seconds'])<1e-8,'Live CM clock discontinuity')
  need(tower.get('terminal') is True or abs(tower['seconds']-plant['seconds'])<1e-8,'Live tower clock discontinuity')
  if require_nominal_recovery:
   # Terminal contact alone is not successful parachute recovery. The nominal
   # engineering bound is the existing ELS three-main design reference,
   # 31.4 ft/s; this does not qualify canopy structure or water impact.
   cfg=landing['configuration'];need(cfg==r['configuration']['landing'],'Landing configuration differs from recovery policy')
   need(cfg['armed'] is True and type(cfg['available_mains']) is int and cfg['available_mains']==3,'Nominal recovery requires three available mains')
   required=['apex_cover_release','drogue_line_stretch','drogue_disconnect_pilot_deploy','main_line_stretch','main_second_reef','main_full_open','water_contact_terminal']
   need(all(name in names for name in required),'Incomplete main-parachute recovery sequence')
   need(impact is not None,'Nominal recovery requires terminal contact')
   if impact is not None:
    v=cm['velocity_m_s'];position=cm['position_m'];radius=math.hypot(*position)
    down=-math.fsum(x*y for x,y in zip(position,v))/radius
    need(math.isfinite(down) and 0<=down<=31.4*.3048,'Nominal three-main descent-speed bound exceeded')
    need(type(impact['downward_speed_m_s']) in (int,float) and abs(down-impact['downward_speed_m_s'])<1e-8,'Reported downward speed differs from physical contact state')
    full=cfg['available_mains']*4200*.3048**2*cfg['cluster_efficiency']
    need(full>0 and math.isfinite(full) and abs(landing['drag_area_m2']-full)<=1e-10*full,'Main parachutes not fully inflated at contact')
    stretch=next((x['seconds'] for x in landing['events'] if x['name']=='main_line_stretch'),None)
    need(stretch is not None and impact['seconds']>=stretch+10+cfg['inflation_s'],'Main inflation unfinished at contact')

 except (KeyError,IndexError,StopIteration,TypeError,ValueError,OverflowError,ZeroDivisionError) as exc:errors.append('Incomplete recovery evidence: '+str(exc))
 return dict(passed=not errors,failures=errors,historical_abort_validated=False,water_response_modeled=False)


