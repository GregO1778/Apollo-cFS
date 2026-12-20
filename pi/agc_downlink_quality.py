"""Source-qualified interpretation diagnostics; no acceptance or invented values.

Re-decodes raw words with the pinned Apollo 17 definitions. Legacy unresolved
and unknown-unit counts remain unchanged. An inactive DAP field is distinct
from an unsupported active configuration or the explicit missing TVC scale.
"""
from collections import Counter
from agc_downlink_history import Definitions


def field_status(field, words):
    if field['decode_error'] is None:
        return 'decoded'
    if field['custom'] != 'FormatAdotsOrOga':
        return 'unresolved_formatter'
    mode = words[84] & 0o60000
    if mode == 0:
        return 'inactive_dap'
    if mode == 0o60000:
        return 'ambiguous_dap_mode'
    if mode == 0o40000:
        if field['decode_error'] == 'Original decoder explicitly lacks this TVC scale':
            return 'missing_active_tvc_scale'
        return 'unsupported_active_tvc_configuration'
    return 'unresolved_formatter'


def artemis_dap(program, fields, words):
    """Artemis072 ERASABLE_ASSIGNMENTS.agc, DAPBIT1/2 in FLAG 6."""
    if program != 'Artemis072' or not any(
            f['index'] == 84 and f['name'] == 'STATE+6' for f in fields):
        return None
    return ('off', 'rcs', 'tvc', 'saturn')[(words[84] >> 13) & 3]


def inspect(program, words):
    decoded = Definitions(program).decode(words)
    mode = artemis_dap(program, decoded['fields'], words)
    counts = Counter(); gaps = []; units = Counter()
    for field in decoded['fields']:
        status = field_status(field, words); counts[status] += 1
        if status != 'decoded':
            detail = {}
            if mode == 'saturn' and status == 'ambiguous_dap_mode':
                # Preserve the legacy formatter error and both raw words.
                detail = dict(autopilot=mode, raw_pair=list(words[field['index']:field['index']+2]))
            gaps.append(dict(**detail, index=field['index'], name=field['name'], status=status,
                             reason=field['decode_error'], value=None,
                             source_file=field['source_file'], source_line=field['source_line']))
        if not field['physical_units_known']:
            # Raw encodings are useful diagnostics, but do not certify the
            # interpretation of individual bits, counts or physical quantities.
            category = ('raw_octal' if field['format'] in ('FMT_OCT', 'FMT_2OCT') else
                        'raw_decimal' if field['format'] in ('FMT_DEC', 'FMT_2DEC') else
                        'scaled_numeric')
            units[category] += 1
    return dict(program=program, list_id=decoded['id_octal'], kind=decoded['kind'],
                definitions_sha256=decoded['definitions_sha256'], field_count=len(decoded['fields']),
                statuses=dict(counts), unresolved_fields=gaps,
                legacy_unresolved_values=decoded['unresolved_values'],
                unknown_units_by_encoding=dict(units),
                legacy_unspecified_units=decoded['unspecified_units'],
                physical_decode_complete=False, full_mission_validated=False,
                limitation='Inactive fields are not decoded physical measurements; unknown units and unsupported active scales remain unqualified')


def summarize(history):
    """Independent quality inventory of a complete, loss-reconciled raw capture."""
    import hashlib,json
    from pathlib import Path
    from mission_wire_history import verify
    from segmented_recording import iter_lines
    from agc_downlink_history import Framer
    path=Path(history);identity=hashlib.sha256(path.read_bytes()).hexdigest()
    integrity=verify(path)
    decoders={n:Framer(Definitions(p)) for n,p in [('CM','Artemis072'),('LM','Luminary210')]}
    totals={n:dict(lists=0,fields=0,statuses=Counter(),unknown_units_by_encoding=Counter(),legacy_unresolved_values=0,legacy_unspecified_units=0) for n in decoders}
    for line in iter_lines(path):
        row=json.loads(line)
        if row['kind']=='start':
            for n,d in decoders.items():
                if row['state']['sources'][n]['definitions_sha256']!=d.definitions.identity:
                    raise ValueError('Recorded AGC definitions do not match pinned source')
        if row['kind']!='barrier':continue
        for n,d in decoders.items():
            for frame in row['state']['frames'][n]:
                packet=d.consume(frame)
                if packet is None:continue
                q=inspect(d.definitions.program,packet['raw_words']);t=totals[n]
                t['lists']+=1;t['fields']+=q['field_count'];t['statuses'].update(q['statuses'])
                t['unknown_units_by_encoding'].update(q['unknown_units_by_encoding'])
                for key in ('legacy_unresolved_values','legacy_unspecified_units'):t[key]+=q[key]
    if hashlib.sha256(path.read_bytes()).hexdigest()!=identity:raise ValueError('Raw capture changed during quality inventory')
    return dict(history_sha256=identity,integrity=integrity,computers=totals,
                physical_decode_complete=False,full_mission_validated=False,
                limitation='Source-based gap inventory only; inactive fields and unknown units do not establish mission coverage')


if __name__=='__main__':
    import argparse,json
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('history',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    if a.output.exists():raise ValueError('New evidence output path required')
    result=summarize(a.history)
    with a.output.open('x',encoding='utf-8') as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps(result,indent=2))
