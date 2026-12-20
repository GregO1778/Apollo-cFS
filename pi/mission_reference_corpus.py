"""Source-bound Apollo 17 comparison records and explicit clock normalization.

No routine in this module initializes or drives the vehicle. Printed precision
and source agreement are never promoted to physical calibration or flight truth.
"""
from decimal import Decimal,InvalidOperation
import hashlib,json,re
from pathlib import Path
ROOT=Path(__file__).resolve().parent
CATALOG_HASHES={'event': 'addd709b94f7d3f5a2b139b61702bafc3f3117d5e319b45080d7dfbaa949aeaa', 'state': 'e739a9bd272f403da5214bb674aeade78a9ffe56fcf4eb349db75d58000c452c'}

def elapsed_hms(text):
    if not isinstance(text,str) or not re.fullmatch(r'\d+:\d{2}:\d{2}(?:\.\d+)?',text):
        raise ValueError('Explicit hours:minutes:seconds required')
    h,m,s=text.split(':');minute=int(m);second=Decimal(s)
    if minute>=60 or second>=60:raise ValueError('Invalid clock field')
    return Decimal(h)*3600+minute*60+second

def report_range_seconds(value,*,basis):
    """Normalize report-range time or the documented updated mission clock.

    At range 65 h the updated clock jumps forward 9600 s. Values in the skipped
    clock interval cannot identify an epoch and are rejected. This conversion
    is not a statement about any individual AGC register or ephemeris epoch.
    """
    if type(value) not in (str,int,float,Decimal):raise ValueError('Finite elapsed time required')
    try:t=Decimal(str(value))
    except InvalidOperation as exc:raise ValueError('Finite elapsed time required') from exc
    if not t.is_finite():raise ValueError('Finite elapsed time required')
    if basis=='report_range':return t
    if basis!='updated_mission_clock':raise ValueError('Unknown clock basis')
    update=Decimal(65*3600);jump=Decimal(9600)
    if update<=t<update+jump:raise ValueError('Time lies in skipped mission-clock interval')
    return t-jump if t>=update+jump else t

def load(kind):
    if kind not in CATALOG_HASHES:raise ValueError('Unknown corpus kind')
    raw=(ROOT/'references'/('apollo17-'+kind+'-corpus-v1.json')).read_bytes()
    if hashlib.sha256(raw).hexdigest()!=CATALOG_HASHES[kind]:raise ValueError('Corpus changed without source review')
    data=json.loads(raw);source=data['source'];p=ROOT/source['file']
    with p.open('rb') as f:actual=hashlib.file_digest(f,'sha256').hexdigest()
    if actual!=source['sha256']:raise ValueError('Source PDF hash mismatch')
    rows=data['events' if kind=='event' else 'states'];last=None;seen=set()
    for row in rows:
        if row['id'] in seen:raise ValueError('Duplicate reference identifier')
        seen.add(row['id']);t=elapsed_hms(row['printed_time'])
        if t!=Decimal(row['range_seconds']) or last is not None and t<=last:raise ValueError('Inconsistent reference chronology')
        last=t
        if kind=='state':
            if Decimal(row['si']['altitude_m'])!=Decimal(row['original']['altitude_nmi'])*1852:raise ValueError('Altitude conversion mismatch')
            if Decimal(row['si']['speed_m_s'])!=Decimal(row['original']['speed_ft_s'])*Decimal('.3048'):raise ValueError('Speed conversion mismatch')
    return data

def independent_ids(required_ids,used_for_initialization_or_calibration):
    """Reject contaminated holdouts; the caller must disclose every input ID."""
    for values in (required_ids,used_for_initialization_or_calibration):
        if not isinstance(values,list) or any(not isinstance(x,str) or not x for x in values) or len(set(values))!=len(values):
            raise ValueError('Unique explicit reference IDs required')
    if not required_ids:raise ValueError('At least one holdout required')
    overlap=set(required_ids)&set(used_for_initialization_or_calibration)
    if overlap:raise ValueError('Reference used as both input and holdout: '+', '.join(sorted(overlap)))
    return list(required_ids)
