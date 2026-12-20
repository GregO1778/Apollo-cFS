"""Independent onboard-storage readings for the Apollo 17 connected history.

Time is in the onboard epoch. A stored zero is not a navigation solution.
REFSMMAT contains only the transmitted six entries. No third row is inferred.
"""
from collections import Counter
import hashlib
import json
from pathlib import Path

# DOWNLINK_LISTS and matching ddd tables. P40-P47 line 251 (CM) and
# 687 (LM) give VGTIG B7 m/cs. INTEGRATION_INITIALIZATION section 2.2
# gives the state epochs in centiseconds. PIPAs are raw signed counts.
def schema(program, identity):
    if program not in ('Artemis072','Luminary210'):
        raise ValueError('Unexpected flight program')
    cm = program == 'Artemis072'
    layout = {100:('TIME2','B28','cs',1)}
    if cm and identity == '77776':
        layout[128] = ('TET','B28','cs',1)
        return layout
    if identity != '77777':
        raise ValueError('Unmapped list')
    for i, name in zip((34,114,128) if cm else (162,14,150), ('TIG','T-OTHER','TET')):
        layout[i] = (name,'B28','cs',1)
    for j, axis in enumerate('XYZ'):
        layout[(60 if cm else 52)+2*j] = ('VGTIG'+axis,'B7','m/s',100)
        layout[(143 if cm else 153)+j] = ('PIPA'+axis,'B14','counts',1)
    for j in range(0,12,2):
        layout[(66 if cm else 28)+j] = ('REFSMMAT'+('+'+str(j) if j else ''),'2','dimensionless',1)
    return layout


def signed(word):
    if type(word) is not int or not 0 <= word < 32768:
        raise ValueError('Invalid AGC word')
    return word if word < 16384 else word-32767


def extract(packet):
    layout = schema(packet['program'],packet['id_octal'])
    words = packet['raw_words']
    if len(words)!=200 or words[0]!=int(packet['id_octal'],8):
        raise ValueError('Wrong AGC list')
    fields = {x['index']:x for x in packet['fields']}
    result = {}
    for i,(name,scale,unit,factor) in layout.items():
        x = fields[i]
        fmt = 'FMT_SP' if unit=='counts' else 'FMT_DP'
        if (x['name'],x['scale_text'],x['format'],x['custom'])!=(name,scale,fmt,''):
            raise ValueError('Unexpected definition '+name)
        raw = signed(words[i])
        if fmt=='FMT_DP':
            raw = (raw*16384+signed(words[i+1])) * {'B28':268435456,'B7':128,'2':2}[scale]/268435456
        mixed = fmt=='FMT_DP' and bool((words[i]^words[i+1])&16384)
        display = raw
        if mixed:
            sign = -1 if words[i]&16384 else 1
            low = words[i+1] if sign==1 else words[i+1]^32767
            display = (signed(words[i])*16384+sign*(low&16383))*x['scale']/268435456
        if display!=x['value']:
            raise ValueError('Arithmetic mismatch '+name)
        result[name] = dict(index=i,unit=unit,arithmetic=raw*factor,display=display*factor,mixed_sign=mixed)
    return result


def audit(path):
    from agc_downlink_history import Definitions
    path = Path(path)
    meta = json.loads(Path(str(path)+'.summary.json').read_bytes())
    definitions = {k:Definitions(v) for k,v in [('CM','Artemis072'),('LM','Luminary210')]}
    h = hashlib.sha256()
    rows = []
    counts = Counter()
    previous = {}
    with path.open('rb') as data:
        for line in data:
            h.update(line)
            if b'"CM"' not in line and b'"LM"' not in line:
                continue
            row = json.loads(line)
            key = row['computer']
            if key not in definitions:
                continue
            e = row['event']
            pkt = definitions[key].decode(e['raw_words'])
            if any(pkt[k]!=e[k] for k in ('program','id_octal','definitions_sha256','fields')):
                raise ValueError('Unverified list')
            if not previous.get(key,0)<=e['start_cycle']<e['end_cycle']:
                raise ValueError('Out of order')
            previous[key] = e['end_cycle']
            readings = extract(pkt)
            rows.append(dict(computer=key,barrier=row['barrier'],end_cycle=e['end_cycle'],values=readings))
            counts[key]+=1
    if not meta['integrity']['output_counts_reconciled'] or meta['decoded_sha256']!=h.hexdigest() or any(
            counts[k]!=meta['event_index']['event_counts'][k+'/known_list'] for k in definitions):
        raise ValueError('Incomplete recording')
    return dict(source=h.hexdigest(),lists=dict(counts),rows=rows)
