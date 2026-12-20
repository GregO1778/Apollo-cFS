"""Match a replay witness to one specific FP8 capture, never by word value alone."""
from collections import Counter
import hashlib
import json
from pathlib import Path
from fp8_digital_history import SOURCE


def classify(read):
    pc, field, value = read['writer'], read['field'], read['word']
    if type(value) is not int or not 0 <= value < 262144:
        raise ValueError('FP8 word outside 18 bits')
    if field == 'DD' and pc == '0000' and value == 0:
        return dict(role='initial DEDA storage', transaction_observed=False)
    if field == 'QL' and pc == '1477':
        return dict(role='EONS10', engine_flag_negative=bool(value & 131072),
                    guidance_bits=value & 131071)
    if field == 'QL' and pc == '5514':
        # The overflow sentinel is a valid numeric bit pattern too.
        if value == 16384:
            return dict(role='QL or overflow constant', unresolved=True)
        signed = value - 262144 if value & 131072 else value
        return dict(role='pericynthion', metres=signed*64*.3048)
    return dict(role='unverified writer', unresolved=True)


def bind(stream, witness, projection_hash, witness_hash):
    stream = Path(stream)
    meta = json.loads(Path(str(stream)+'.summary.json').read_bytes())
    if meta['definitions_sha256']['AGS'] != SOURCE:
        raise ValueError('FP8 definition mismatch')
    data = Path(witness).read_bytes()
    if hashlib.sha256(data).hexdigest() != witness_hash:
        raise ValueError('Unrecognized writer evidence')
    replay = json.loads(data)
    if replay['frames'] != meta['raw_frames']['AGS'] or replay['ticks'] != meta['integrity']['barriers']:
        raise ValueError('Replay bounds do not match')
    reads = iter(replay['reads'])
    digest = hashlib.sha256()
    projection = hashlib.sha256()
    attributed = []
    with stream.open('rb') as source:
        for line in source:
            digest.update(line)
            if b'"telemetry_field"' not in line:
                continue
            row = json.loads(line)
            e = row['event']
            if row['computer'] != 'AGS' or e['kind'] != 'telemetry_field':
                continue
            name = e['field']['name']
            if name not in ('QL','DD'):
                continue
            key = (e['sequence'],e['cycle'],name,e['raw_word'])
            projection.update(('%d %d %s %d\n'%key).encode())
            read = next(reads,None)
            if read is None or key != tuple(read[k] for k in ('sequence','cycle','field','word')):
                raise ValueError('Mismatched FP8 read')
            if not e['identification']['cycle'] <= read['read_cycle'] <= e['cycle']:
                raise ValueError('Read outside identification/data interval')
            attributed.append(dict(read,**classify(read)))
    if next(reads,None) is not None or not attributed:
        raise ValueError('Extra or empty writer evidence')
    if projection.hexdigest()!=projection_hash or digest.hexdigest()!=meta['decoded_sha256']:
        raise ValueError('Capture identity mismatch')
    return dict(roles=dict(Counter(r['role'] for r in attributed)),samples=attributed,
                stream_sha256=digest.hexdigest(),projection_sha256=projection_hash,
                replay_sha256=witness_hash, provenance='Local instruction replay matched to Pi wire history',
                physical_validation=False)
