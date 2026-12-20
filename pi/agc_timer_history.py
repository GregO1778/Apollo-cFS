"""Correlate downlinked TIME2/TIME1 with exact AGC bus transmit cycles."""
import hashlib
import json
from pathlib import Path
from agc_downlink_history import Framer, Definitions
from mission_wire_history import verify
from segmented_recording import iter_lines

PINS = {
    'original/vendor/yaAGC/agc_engine.c':'9c59728cdd968503caaaafe50a18ab3ed841f6176da3299c137f3a6a158fcbef',
    'original/programs/Artemis072/DOWNLINK_LISTS.agc':'931d33b0e3394efb929be6e9f15754b4b35ff624883539a69306e4d53e5f3fae',
    'original/programs/Luminary210/DOWNLINK_LISTS.agc':'dd241101308b19f9906cc54c10baa0b4f97747ff155967be830d4645bc5366ea',
}


def clock_pair(high,low):
    if any(type(x) is not int or not 0<=x<=0o37777 for x in (high,low)):
        raise ValueError('Expected nonnegative startup timer halves')
    return high*16384+low


def audit(path):
    root=Path(__file__).resolve().parent
    for file,expected in PINS.items():
        if hashlib.sha256((root/file).read_bytes()).hexdigest()!=expected:
            raise ValueError('AGC timer source changed')
    ledger=verify(path)
    readers={key:Framer(Definitions(program)) for key,program in [('CM','Artemis072'),('LM','Luminary210')]}
    samples={key:[] for key in readers}
    timestamps={}
    for line in iter_lines(path):
        rec=json.loads(line)
        if rec['kind']=='start':
            for key,reader in readers.items():
                if rec['state']['sources'][key]['definitions_sha256']!=reader.definitions.identity:
                    raise ValueError('AGC definition mismatch')
        if rec['kind']!='barrier':continue
        for key,reader in readers.items():
            for frame in rec['state']['frames'][key]:
                packet=reader.consume(frame)
                if frame['address']==0o34 and len(reader.words)==101:
                    timestamps[key]=[frame['cycle']]
                if frame['address']==0o35 and len(reader.words)==102:
                    timestamps[key].append(frame['cycle'])
                if packet is None:continue
                timer=[x for x in packet['fields'] if x['name']=='TIME2']
                if not timer:continue
                item,=timer
                if (item['index'],item['format'],item['scale_text'])!=(100,'FMT_DP','B28'):
                    raise ValueError('Unexpected timer definition')
                high,low=packet['raw_words'][100:102]
                cs=clock_pair(high,low)
                first,last=timestamps.pop(key)
                if item['value']!=cs or not packet['start_cycle']<=first<=last<=packet['end_cycle']:
                    raise ValueError('Timer reconstruction mismatch')
                samples[key].append(dict(list_id=packet['id_octal'],time2=high,time1=low,
                    centiseconds=cs,high_cycle=first,low_cycle=last,
                    offset_numerator=cs*10240-last*12))
    stats={}
    for key,seq in samples.items():
        if not seq:raise ValueError('No complete timer pairs')
        delta=[x['offset_numerator']/1024000 for x in seq]
        stats[key]=dict(pairs=len(seq),min_offset_s=min(delta),max_offset_s=max(delta),
                        backwards=sum(x['centiseconds']>y['centiseconds'] for x,y in zip(seq,seq[1:])),
                        framing=readers[key].status())
    return dict(sources=PINS,ledger=ledger,stats=stats,samples=samples,offset_denominator=1024000,
        note='Internal clock minus low-word transmission time. No mission epoch or historical time inferred.')

