"""Check indexed transitions against raw wire words without the event decoder."""
import hashlib
import json
from collections import Counter
from pathlib import Path
from segmented_recording import iter_lines
from mission_wire_history import verify, CLOCKS
from lvdc_hardware_history import FUNCTIONS


def audit(history, stream):
    ledger = verify(history)
    previous = {}
    counts = Counter()
    transitions = Counter()
    errors = Counter()
    pending = None
    buffers = {'CM':[], 'LM':[]}
    digest = hashlib.sha256()
    with Path(stream).open('rb') as data:
        for line in iter_lines(history):
            record = json.loads(line)
            if record['kind'] != 'barrier':
                continue
            row = record['state']
            for cpu in ('CM','LM','AGS','LVDC'):
                for frame in row['frames'][cpu]:
                    address, word = frame['address'], frame['value']
                    agc = cpu in ('CM','LM')
                    if agc:
                        if address not in (0o34,0o35):
                            continue
                        buf = buffers[cpu]
                        if address != 0o34 + len(buf)%2:
                            raise ValueError('Unframed AGC data. Audit requires uninterrupted lists')
                        buf.append(word)
                        if len(buf) < (260 if buf[0] in (0o1776,0o1777) else 200):
                            continue
                    line = data.readline()
                    item = json.loads(line)
                    digest.update(line)
                    counts[cpu] += 1
                    event = item['event']
                    clock = item['computer_seconds']
                    num, den = CLOCKS[cpu]
                    if (item['computer'] != cpu or item['barrier'] != row['sequence']
                            or clock['denominator'] <= 0
                            or clock['numerator']*den != frame['cycle']*num*clock['denominator']):
                        raise ValueError('Event clock or origin mismatch')
                    expected = {}
                    if agc:
                        words = event['raw_words']
                        if words != buf or event['end_cycle'] != frame['cycle']:
                            raise ValueError('AGC list endpoint mismatch')
                        buf.clear()
                        expected['list_id'] = format(words[0],'05o')
                        for field in event['fields']:
                            if field['decode_error']:
                                i = field['index']
                                errors[(cpu,field['name'],field['decode_error'],words[84]&0o60000,
                                        tuple(words[i:i+2]))] += 1
                    else:
                        if (event['raw_word'],event['sequence'],event['cycle']) != (word,frame['sequence'],frame['cycle']):
                            raise ValueError('Raw event mismatch')
                    if cpu == 'AGS':
                        if address == 0o40:
                            expected = {key:word&mask == 0 for key,mask in
                                        [('engine_on',1024),('engine_off',512),('test_mode_failure',256)]}
                            expected['engine_contact_conflict'] = (word&1536)==0
                        if address == 0o37:
                            pending = word >> 12
                        if address == 0o36:
                            if pending == 45:
                                expected['ascent_engine_on_contact'] = word&2048 == 0
                            pending = None
                    elif cpu == 'LVDC':
                        port = address % 128
                        if port == 6:
                            expected['mode'] = word // 1048576 % 8
                        elif address < 512 and port in FUNCTIONS:
                            expected['command_'+str(port)] = word
                    want = {}
                    for name,value in expected.items():
                        key = cpu+'/'+name
                        if previous.get(key) != value:
                            want[key] = (key not in previous, previous.get(key),value)
                            previous[key] = value
                    changes = event.get('wire_observations',[])
                    if len(changes) != len(want):
                        raise ValueError('Missing or extra transition')
                    for change in changes:
                        key = change['signal']
                        if (want.pop(key) != (change['initial'],change['previous'],change['value'])
                                or change['sequence'] != frame['sequence'] or change['cycle'] != frame['cycle']
                                or change['barrier'] != row['sequence']):
                            raise ValueError('Transition mismatch')
                        transitions[key] += int(not change['initial'])
        if data.read(1):
            raise ValueError('Extra decoded data')
    summary=json.loads(Path(str(stream)+'.summary.json').read_bytes())
    if any(len(buf)!=summary['decoders'][cpu]['pending_words'] for cpu,buf in buffers.items()):
        raise ValueError('AGC pending count mismatch')
    if (counts != summary['decoded_events'] or transitions != summary['event_index']['transitions']
            or ledger != summary['integrity'] or digest.hexdigest() != summary['decoded_sha256']):
        raise ValueError('Summary mismatch')
    return dict(events=dict(counts),transitions=dict(transitions),sha256=digest.hexdigest(),
                unavailable=[[*k,n] for k,n in errors.items()],physical_validation=False)


if __name__=='__main__':
    import sys
    result=audit(Path(sys.argv[1]),Path(sys.argv[2]))
    with Path(sys.argv[3]).open('x') as out:
        json.dump(result,out,indent=2)

