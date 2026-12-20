"""PDS Apollo 17 photo ephemeris inventory; never silently repairs source data.

The state vectors are reconstructed camera-epoch samples, not a continuous
trajectory or independent truth covariance. Missing sigma fields stay missing.
"""
import csv,hashlib,io,math,re
from datetime import datetime,timezone
from decimal import Decimal,InvalidOperation
from pathlib import Path
import xml.etree.ElementTree as ET
from mission_reference_corpus import independent_ids
ROOT=Path(__file__).resolve().parent
SOURCES={'metriccam': {'csv': '2a0e191c106f69ce343a829bb8b265678f533808fc5fe5c828d781fc6b087976', 'xml': 'be303d09d4171dca24b4324d8b33e0da947f455397d4cfc0c4debdc171ce597a'}, 'pancam': {'csv': '1a89032301b660121a207fe5aa525fa03ec38c477f1062db7e46404af375490b', 'xml': '6afb13658d7225f39aeb60ed7d35abd0b8afbdca55b41282b9bd14b77c172c2c'}}
NS={'p':'http://pds.nasa.gov/pds4/pds/v1'}
POS=('x1950_x','x1950_y','x1950_z')
VEL=('x1950_xdot','x1950_ydot','x1950_zdot')
SPOS=('selenographic_x','selenographic_y','selenographic_z')
SVEL=('selenographic_xdot','selenographic_ydot','selenographic_zdot')
SIG=('sigma_x','sigma_y','sigma_z','sigma_xdot','sigma_ydot','sigma_zdot')


def number(value):
 if not isinstance(value,str) or not value.strip():raise ValueError('Missing numeric field')
 try:v=Decimal(value)
 except InvalidOperation:raise ValueError('Invalid decimal field') from None
 if not v.is_finite() or abs(v)>Decimal('1e12'):raise ValueError('Non-finite or unbounded decimal field')
 return v


def interval(value):
 v=number(value);half=Decimal(5).scaleb(v.as_tuple().exponent-1)
 return float(v-half),float(v+half)


def norm_interval(values):
 bounds=[interval(v) for v in values]
 low=[0 if a<=0<=b else min(abs(a),abs(b)) for a,b in bounds]
 high=[max(abs(a),abs(b)) for a,b in bounds]
 return math.hypot(*low),math.hypot(*high)


def overlap(a,b):return max(a[0],b[0])<=min(a[1],b[1])+1e-10


def timestamp(value):
 if not isinstance(value,str) or not re.fullmatch(r'1972-12-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?Z?',value):raise ValueError('Explicit Apollo 17 UTC timestamp required')
 return datetime.fromisoformat(value.removesuffix('Z')).replace(tzinfo=timezone.utc)


def inspect_row(row,*,start,stop):
 issues=[];vectors={};uncertainty=[]
 if row.get('mission')!='AS17' or row.get('camera') not in ('M','P'):issues.append('mission_or_camera')
 try:
  when=timestamp(row['utc_time_str'])
  if not start<=when<=stop:issues.append('outside_label_time_range')
 except (KeyError,ValueError):issues.append('invalid_utc')
 for name,fields in [('position_m',POS),('velocity_m_s',VEL),('selenographic_position_m',SPOS),('selenographic_inertial_velocity_m_s',SVEL)]:
  try:vectors[name]=[str(number(row[k])*1000) for k in fields]
  except (KeyError,ValueError):issues.append('invalid_'+name);vectors[name]=None
 for key in SIG:
  try:
   v=number(row[key]);assert v>=0;uncertainty.append(str(v*1000))
  except (KeyError,ValueError,AssertionError):uncertainty.append(None)
 for label,first,second in [('position_radius',POS,None),('position_frame_norm',POS,SPOS),('velocity_frame_norm',VEL,SVEL)]:
  try:
   a=norm_interval([row[k] for k in first]);b=norm_interval([row[k] for k in second]) if second else interval(row['spacecraft_radius'])
   if not overlap(a,b):issues.append(label+'_inconsistent_with_printed_precision')
  except (KeyError,ValueError):issues.append(label+'_unavailable')
 # Radius-minus-altitude uses the 1738.09 km mean sphere documented by APE.
 try:
  lo,hi=interval(row['spacecraft_radius']);al,ah=interval(row['spacecraft_altitude'])
  if not overlap((lo-ah,hi-al),(1738.09,1738.09)):issues.append('radius_altitude_inconsistent_with_ape_sphere')
 except (KeyError,ValueError):issues.append('radius_altitude_unavailable')
 return dict(image=row.get('image_name'),orbit=row.get('orbit_number'),utc_printed=row.get('utc_time_str'),central_clock_printed=row.get('cte_time'),**vectors,source_sigma_si=uncertainty,source_issues=issues,frame='mean_1950_moon_centered_inertial',selenographic_velocity_kind='inertial_components',source_accuracy_qualified=False,eligible_for_historical_comparison=False)


def load(camera,*,directory=None):
 if camera not in SOURCES:raise ValueError('Known PDS camera product required')
 directory=Path(directory) if directory else ROOT/'references/apollo17-pds-v1'
 source=SOURCES[camera];raw={}
 for ext in ('csv','xml'):
  p=directory/f'as17_{camera}_state_vectors.{ext}';raw[ext]=p.read_bytes()
  if hashlib.sha256(raw[ext]).hexdigest()!=source[ext]:raise ValueError('PDS source identity changed')
 label=ET.fromstring(raw['xml']);table=label.find('.//p:Table_Delimited',NS);fields=table.findall('p:Record_Delimited/p:Field_Delimited',NS)
 names=[f.findtext('p:name',namespaces=NS) for f in fields]
 if len(names)!=79:raise ValueError('Unexpected PDS field count')
 for f in fields:
  name=f.findtext('p:name',namespaces=NS)
  if name in POS+SPOS+SIG[:3] and f.findtext('p:unit',namespaces=NS)!='km':raise ValueError('Position unit mismatch')
  if name in VEL+SVEL+SIG[3:] and f.findtext('p:unit',namespaces=NS)!='km/s':raise ValueError('Velocity unit mismatch')
 reader=csv.DictReader(io.StringIO(raw['csv'].decode('ascii'),newline=''))
 if reader.fieldnames!=names:raise ValueError('PDS header differs from detached label')
 rows=list(reader)
 if len(rows)!=int(table.findtext('p:records',namespaces=NS)) or any(None in row or any(v is None for v in row.values()) for row in rows):raise ValueError('PDS record count or width mismatch')
 for key in ('image_name','state_vector_id'):
  if len({x[key] for x in rows})!=len(rows):raise ValueError('Duplicate PDS record identity')
 start=timestamp(label.findtext('.//p:start_date_time',namespaces=NS));stop=timestamp(label.findtext('.//p:stop_date_time',namespaces=NS))
 records=[inspect_row(row,start=start,stop=stop) for row in rows]
 return dict(camera=camera,source_sha256=source.copy(),records=records,rows=len(records),source_rows_with_issues=sum(bool(x['source_issues']) for x in records),rows_with_complete_sigma=sum(all(v is not None for v in x['source_sigma_si']) for x in records),ready=False,historical_agreement_passed=None,scope='Sample inventory and source consistency only; no trajectory interpolation, calibration or comparison')


def holdout_readiness(selected_ids,used_for_initialization_or_calibration,*,directory=None):
 selected=independent_ids(selected_ids,used_for_initialization_or_calibration);catalog={x['image']:x for c in SOURCES for x in load(c,directory=directory)['records']}
 if set(selected)-catalog.keys() or set(used_for_initialization_or_calibration)-catalog.keys():raise ValueError('Unknown PDS image identity')
 used_orbits={catalog[x]['orbit'] for x in used_for_initialization_or_calibration}
 if any(catalog[x]['orbit'] in used_orbits for x in selected):raise ValueError('Calibration and holdout share an orbital arc')
 records=[]
 for key in selected:
  row=catalog[key].copy();row['blockers']=row['source_issues']+['Independent mean-1950 frame transformation must be qualified','UTC versus recorded central-clock epoch requires source resolution','Source sigma and full trajectory error budget require qualification'];records.append(row)
 return dict(ready=False,records=records,historical_agreement_passed=None)
