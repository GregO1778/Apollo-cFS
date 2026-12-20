"""Supplementary interpretations for Apollo 17 recorded downlink slots.

Preserve pinned VirtualAGC display output. Physical interpretations are
engineering estimates unless independently qualified. A count is not a lock.
"""
import json
from pathlib import Path

TABLE = json.loads((Path(__file__).parent/'references/agc-review-v1.json').read_bytes())
RULES = {(r['list'], r['index']): r for r in TABLE}
if len(RULES) != len(TABLE):
    raise ValueError('Duplicate AGC unit rule')


def interpret(event):
    key = event['program'] + '/' + event['id_octal']
    words = event['raw_words']
    for field in event['fields']:
        i = field['index']
        rule = RULES.get((key, i))
        if rule is None:
            continue
        if any(field[k] != rule[k] for k in ('name','source_file','source_line','format','scale_text','custom')):
            raise ValueError('AGC downlink definition mismatch')
        v = field['value']
        if v is None:
            raise ValueError('Missing reviewed display value')
        if rule['input'] == 'unsigned':
            v = words[i]
        gain = rule['gain']
        if rule.get('mask') and words[126] & rule['mask']:
            gain = rule['alternate_gain']
        yield dict(index=i, name=field['name'], value=(v-rule['zero'])*gain,
                   unit=rule['unit'], basis=rule['basis'], status=rule['status'])
