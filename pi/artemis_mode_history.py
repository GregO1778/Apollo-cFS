"""Identify Artemis autopilot ownership separately from rate scaling."""
from collections import Counter
import hashlib
import json
from pathlib import Path
from agc_downlink_history import Definitions

SOURCES = {
    'ERASABLE_ASSIGNMENTS.agc': '1dea18a9c558e3cd344cf9b96cc444a6e9770b73c3931970c48257902d652fe7',
    'EXTENDED_VERBS.agc': '7fd3ca5b58ce98ad4fc36b09f56f53bb2fe3eed89037c9dcb3e9b2767b01b781',
}
MODES = ('inactive', 'RCS', 'TVC', 'Saturn')


def check_sources():
    root = Path(__file__).resolve().parent/'original/programs/Artemis072'
    for name, digest in SOURCES.items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest() != digest:
            raise ValueError('Artemis flag source changed')


def mode(packet):
    if packet['program'] != 'Artemis072':
        raise ValueError('Artemis downlink required')
    flag, = [f for f in packet['fields'] if f['index'] == 84]
    if flag['name'] != 'STATE+6':
        raise ValueError('Missing FLAGWRD6')
    word = packet['raw_words'][84]
    if type(word) is not int or not 0 <= word <= 0o77777:
        raise ValueError('Expected a 15-bit flag word')
    # ERASABLE_ASSIGNMENTS 968 and 974. EXTENDED_VERBS 582-584 sets
    # both bits for SATSTICK control. This does not prove IU selection.
    return MODES[(word >> 13) & 3]


def raw_rate_counts(packet):
    """Count raw unresolved slots without asserting that a rate was measured."""
    counts = Counter()
    for field in packet['fields']:
        if field['custom'] != 'FormatAdotsOrOga' or field['decode_error'] is None:
            continue
        i = field['index']
        words = packet['raw_words'][i:i+2]
        if i < 0 or len(words) != 2 or any(type(v) is not int or not 0 <= v <= 0o77777 for v in words):
            raise ValueError('Invalid rate pair')
        kind = 'positive_zero' if words == [0, 0] else (
            'negative_zero' if words == [0o77777]*2 else 'other')
        counts[kind] += 1
    return counts


def audit(stream):
    check_sources()
    stream = Path(stream)
    meta = json.loads(Path(str(stream)+'.summary.json').read_bytes())
    if not meta['integrity']['output_counts_reconciled']:
        raise ValueError('Incomplete capture')
    definitions = Definitions('Artemis072')
    counts, unresolved, changes = Counter(), Counter(), []
    raw = {}
    h = hashlib.sha256()
    previous = 0
    with stream.open('rb') as f:
        for line in f:
            h.update(line)
            if b'"CM"' not in line:
                continue
            row = json.loads(line)
            if row['computer'] != 'CM':
                continue
            event = row['event']
            pkt = definitions.decode(event['raw_words'])
            if (event['program'] != pkt['program'] or event['fields'] != pkt['fields']
                    or event['definitions_sha256'] != pkt['definitions_sha256']
                    or not previous <= event['start_cycle'] < event['end_cycle']):
                raise ValueError('Inconsistent list or cycle order')
            previous = event['end_cycle']
            owner = mode(pkt)
            counts[owner] += 1
            raw.setdefault(owner, Counter()).update(raw_rate_counts(pkt))
            unresolved[owner] += sum(x['custom'] == 'FormatAdotsOrOga' and
                                     x['decode_error'] is not None for x in pkt['fields'])
            if not changes or changes[-1]['mode'] != owner:
                changes.append(dict(mode=owner, list_end_cycle=previous,
                                    barrier=row['barrier'], state6=oct(pkt['raw_words'][84])))
    if (not counts or h.hexdigest() != meta['decoded_sha256'] or
            sum(counts.values()) != meta['event_index']['event_counts']['CM/known_list']):
        raise ValueError('Missing or changed CM history')
    return dict(sources=SOURCES, stream_sha256=h.hexdigest(), lists=dict(counts),
                raw_unscaled_pairs=raw, first_observed=changes, rate_fields_without_scale=dict(unresolved),
                scope='Flag sample per completed CM list. No inferred rates, exact switching instants or control authority.')
