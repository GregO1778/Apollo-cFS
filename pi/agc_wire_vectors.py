"""Recover downlink state-vector units from Artemis and Luminary geometry.

Downlink storage uses B29 metres and B7 metres per centisecond in both
spheres. A zero-filled memory block does not establish a valid navigation fix.
"""
from pathlib import Path
import hashlib
import json
from agc_state_units import decode_arithmetic
from agc_downlink_history import Definitions

GEOMETRY = {
    'Artemis072': ('CSM_GEOMETRY.agc',186,'9d3598ee2d21bffcd0e04f15005ea97c8d8bfb4cd32fea87abf34250c9769b74'),
    'Luminary210': ('LEM_GEOMETRY.agc',30,'731504cf4fd1723f51e3c2b15bea83a3cbc6aea499ca4d6ea1e3ee159b3b6780'),
}


def state_vector(packet):
    if packet['id_octal'] != '77777' or packet['program'] not in GEOMETRY:
        raise ValueError('Expected CM or LM coast/align list')
    output = {}
    for start, prefix, key, power in [(0,'R','position_m',29),(6,'V','velocity_m_s',7)]:
        for other in (False,True):
            field = prefix+('-OTHER' if other else 'N')
            base = 2 + start + (100 if (packet['program']=='Artemis072') == other else 0)
            components = []
            for offset in (0,2,4):
                i=base+offset
                name=field+('+'+str(offset) if offset else '')
                f,=[x for x in packet['fields'] if x['index']==i]
                if (f['name'],f['scale_text'],f['format'],f['custom'])!=(name,'B'+str(power),'FMT_DP',''):
                    raise ValueError('Unexpected state-vector definition')
                original=decode_arithmetic(packet['raw_words'][i:i+2],2**power)
                if original!=f['value']:
                    raise ValueError('Inconsistent AGC arithmetic for '+name)
                components.append(original*(100 if power==7 else 1))
            output[('other_' if other else 'own_')+key]=components
    return output


def resolve(stream):
    root=Path(__file__).resolve().parent/'original/programs'
    for program,(filename,_,expected) in GEOMETRY.items():
        if hashlib.sha256((root/program/filename).read_bytes()).hexdigest()!=expected:
            raise ValueError('Geometry routine changed')
    meta=json.loads(Path(str(stream)+'.summary.json').read_bytes())
    if not meta['integrity']['output_counts_reconciled']:
        raise ValueError('Unreconciled source recording')
    programs={'CM':Definitions('Artemis072'),'LM':Definitions('Luminary210')}
    out={'CM':[],'LM':[]}
    digest=hashlib.sha256()
    with Path(stream).open('rb') as f:
        for line in f:
            digest.update(line)
            if b'"computer":"CM"' not in line and b'"computer":"LM"' not in line:continue
            row=json.loads(line)
            name=row['computer']
            event=row['event']
            if event['id_octal']!='77777':continue
            packet=programs[name].decode(event['raw_words'])
            if packet['fields']!=event['fields'] or packet['definitions_sha256']!=event['definitions_sha256']:
                raise ValueError('Downlink definition mismatch')
            out[name].append(dict(end_sequence=event['end_sequence'],end_cycle=event['end_cycle'],
                                  **state_vector(packet)))
    if digest.hexdigest()!=meta['decoded_sha256'] or not all(out.values()):
        raise ValueError('Missing or changed telemetry')
    return dict(stream_sha256=digest.hexdigest(),sources=GEOMETRY,vectors=out,
                newly_dimensioned_values=6*sum(map(len,out.values())),navigation_validity_assessed=False)

