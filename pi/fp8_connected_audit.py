"""Bind a long FP8 instruction trace to exact downlink observations."""
import hashlib
from collections import Counter

def read_epoch(residue,id_cycle,output_cycle):
    """Lift an unsigned low word only within a unique ID/data interval."""
    modulus=1<<32
    if any(type(v)!=int or v<0 for v in (residue,id_cycle,output_cycle)) or residue>=modulus:
        raise ValueError('Invalid counter word or cycle')
    if not 0<=output_cycle-id_cycle<modulus:raise ValueError('Ambiguous writer interval')
    cycle=output_cycle-(output_cycle-residue)%modulus
    if cycle<id_cycle:raise ValueError('Read outside transmitted field interval')
    return cycle

def audit(witness,units,ledger,startup):
    from fp8_writer_history import classify
    if witness['frames']!=ledger['frames']['AGS'] or witness['ticks']!=ledger['barriers']:
        raise ValueError('Writer bounds differ from recorded mission')
    h=hashlib.sha256()
    roles=Counter()
    previous=0
    for r in witness['reads']:
        key=r['sequence'],r['cycle'],r['field'],r['word']
        h.update(('%d %d %s %d\n'%key).encode())
        if r['sequence']<=previous or not 0<=r['cycle']-r['read_cycle']<100:
            raise ValueError('Writer order or delay mismatch')
        previous=r['sequence']
        role=classify(r)
        if role.get('unresolved'):raise ValueError('Unresolved FP8 writer')
        roles[role['role']]+=1
    if h.hexdigest()!=units['ddql']:raise ValueError('FP8 projection mismatch')
    if any(k.endswith('/unresolved') for k in units['digital']):
        raise ValueError('Noncanonical digital word')
    count=sum(roles.values())+units['ags']['decoded']+sum(units['digital'].values())
    if count!=sum(units['fp8'].values()):raise ValueError('Unclassified telemetry')
    breaks=units['ags']['first_breaks']
    if len(breaks)!=1 or units['ags']['identifier_discontinuities']!=1:
        raise ValueError('Expected one observed startup discontinuity')
    evt=startup['events']
    if ([x[1:] for x in evt[:4]]!=[['id',1],['id',2],['TMIE2',1],['id',1]]
        or not evt[1][0]<evt[2][0]<evt[3][0]==breaks[0]['id_cycle']):
        raise ValueError('Missing initialization witness')
    return dict(telemetry_fields=count,roles=dict(roles),digital=sum(units['digital'].values()),
        numeric=units['ags']['decoded'],startup_reset_cycle=evt[2][0],projection=h.hexdigest())
