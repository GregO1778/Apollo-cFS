"""Reviewed APE lunar-orbit references; no initialization or fitted flight data.

These are sparse reconstructed vectors, not direct measurements or a complete
mission trajectory. Inertial velocity components must not receive a second
omega-cross-position correction when merely rotating their coordinate axes.
"""
from decimal import Decimal
import hashlib,json
from pathlib import Path
from mission_reference_corpus import elapsed_hms,independent_ids
from reference_uncertainty import rotation
ROOT=Path(__file__).resolve().parent
CATALOG_SHA256='0500c5431c2aa3059245ecd1ea609d2e186e529573eb4e75c0e04c9de49a10c7'

def load():
 raw=(ROOT/'references/apollo17-ape-initial-vectors-v1.json').read_bytes()
 if hashlib.sha256(raw).hexdigest()!=CATALOG_SHA256:raise ValueError('APE transcription changed without review')
 d=json.loads(raw)
 with (ROOT/d['source']['file']).open('rb') as f:actual=hashlib.file_digest(f,'sha256').hexdigest()
 if actual!=d['source']['sha256']:raise ValueError('APE source identity mismatch')
 seen=set()
 for row in d['states']:
  if row['id'] in seen:raise ValueError('Duplicate APE record')
  seen.add(row['id']);elapsed_hms(row['printed_time_from_base'])
  for source,si in [('position_km','position_m'),('velocity_km_s','velocity_m_s')]:
   if len(row[source])!=3 or len(row[si])!=3:raise ValueError('Three vector components required')
   for x,y in zip(row[source],row[si]):
    a,b=Decimal(x),Decimal(y)
    if not a.is_finite() or not b.is_finite() or a*1000!=b:raise ValueError('APE unit conversion mismatch')
  if row['frame']!='selenographic_instantaneous_inertial':raise ValueError('Unreviewed APE frame')
 return d

def rotate_inertial_components(position_m,velocity_m_s,source_to_target):
 """Change axes for an already inertial velocity, with no rotating-rate term.

Caller must supply the independently established epoch-dependent rotation.
This does not supply Koziell libration, an epoch, or a frame uncertainty bound.
 """
 r=rotation(source_to_target)
 vectors=[]
 for vector in (position_m,velocity_m_s):
  import math
  if not isinstance(vector,(list,tuple)) or len(vector)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in vector):raise ValueError('Finite three-vector required')
  vectors.append([sum(a*b for a,b in zip(row,vector)) for row in r])
 if not all(math.isfinite(v) for vector in vectors for v in vector):raise ValueError('Vector rotation overflow')
 return dict(position_m=vectors[0],velocity_m_s=vectors[1],velocity_kind='inertial_components',frame_model_qualified=False)

def holdout_readiness(selected_ids,used_for_initialization_or_calibration):
 selected=independent_ids(selected_ids,used_for_initialization_or_calibration);d=load();states={r['id']:r for r in d['states']}
 if set(selected)-states.keys():raise ValueError('Unknown APE reference')
 rows=[]
 for key in selected:
  s=states[key];blockers=list(s['anomalies'])
  blockers+=['Absolute epoch conflicts with printed base-year; explicit reviewed resolution required',
             'Koziell instantaneous axes to comparison frame require an independently qualified transform',
             'Source position/velocity reconstruction uncertainty is not supplied; printed precision is not accuracy']
  rows.append(dict(id=key,position_m=s['position_m'],velocity_m_s=s['velocity_m_s'],full_vector_available=True,blockers=blockers,eligible_for_historical_comparison=False))
 return dict(records=rows,ready=False,historical_agreement_passed=None,scope='Sparse CM lunar-orbit reference inventory only')
