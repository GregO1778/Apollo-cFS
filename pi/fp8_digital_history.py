"""FP8 digital fields. Line numbers refer to the checked FP8.aea listing."""
import hashlib
import json
from collections import Counter
from pathlib import Path

SOURCE = 'f8dced0968105d5f9caa5db8e9fe37b2776bbd5350e7a51eb4c915e12cc464cd'
MODES = ('attitude hold', 'rendezvous steering', 'acquisition steering',
         'IMU alignment', 'telemetry reset branch', 'orbital alignment',
         'calibration', 'INCMU7 branch')


def interpret(name, word):
    if type(word) is not int or not 0 <= word < 1 << 18:
        raise ValueError('18-bit FP8 word required')
    # CLA and TMI select on the sign bit, even when low bits are nonzero.
    if name in ('RMF', 'CMF'):
        return dict(kind='flag', asserted=bool(word & 0o400000), source_lines=[910,915])
    if name == 'ADST':
        if word >= 512:
            return dict(kind='unresolved', reason='Outside three octal digits')
        return dict(kind='address', octal=format(word,'03o'), source_lines=[4379,4394])
    if name == 'S0':
        if word % 16384 or word >= 8*16384:
            return dict(kind='unresolved', reason='Noncanonical B3 selector')
        return dict(kind='selector', selector=word//16384, branch=MODES[word//16384],
                    source_lines=[1039,1117,2141,2152])
    if name == 'DISC1C':
        return dict(kind='contacts', ascent_on=not bool(word & 2048),
                    descent_on=not bool(word & 4096), source_lines=[1058,1062,2683,2692])
    if name == 'MU8S12':
        # Preserve the combined word. No separation into two unobserved operands.
        return dict(kind='combined', octal=format(word,'06o'),
                    failure_branch=not bool((word-3*16384) & 0o400000), source_lines=[812,817])
    if name == 'DD':
        return dict(kind='unresolved', reason='DEDA address, scale and transaction ownership required')
    if name == 'QL':
        return dict(kind='unresolved', reason='QL or EONS10 writer required')
    return None


def summarize(path):
    path = Path(path)
    summary = json.loads(Path(str(path)+'.summary.json').read_bytes())
    if summary['definitions_sha256']['AGS'] != SOURCE:
        raise ValueError('Unreviewed FP8 source')
    counts = Counter()
    states = {}
    changes = []
    digest = hashlib.sha256()
    physical = 0
    unresolved = Counter()
    with path.open('rb') as stream:
        for raw in stream:
            digest.update(raw)
            item = json.loads(raw)
            e = item['event']
            if item['computer'] != 'AGS' or e['kind'] != 'telemetry_field':
                continue
            name = e['field']['name']
            state = interpret(name,e['raw_word'])
            if state is None:
                if e.get('physical_units_known') is not True:
                    raise ValueError('Unaccounted FP8 field')
                physical += 1
                continue
            if state['kind']=='unresolved':
                unresolved[name] += 1
            else:
                counts[name] += 1
            if states.get(name) != state:
                changes.append(dict(name=name, cycle=e['cycle'],sequence=e['sequence'],
                                    initial=name not in states, state=state))
                states[name] = state
    if digest.hexdigest() != summary['decoded_sha256']:
        raise ValueError('Stream hash mismatch')
    total = physical + sum(counts.values()) + sum(unresolved.values())
    if total != summary['decoders']['AGS']['telemetry_fields']:
        raise ValueError('Incomplete sample ledger')
    return dict(total=total, engineering=physical, digital=dict(counts),
                unresolved=dict(unresolved), transitions=changes, source=SOURCE,
                stream=digest.hexdigest(), physical_validation=False)


if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stream',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    report=summarize(args.stream)
    with args.output.open('x',encoding='utf8') as out:
        json.dump(report,out,indent=2,allow_nan=False)
