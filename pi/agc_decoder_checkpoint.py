"""Preserve AGC decoder state across recording boundaries, independently of CPU state."""
import hashlib,json
from agc_downlink_history import Framer

KEYS=('words','word_order','expected','zero','sequence','cycle','start_cycle',
      'completed','aborted','orphan_words','discarded_words')


def save(f,chain):
    if len(bytes.fromhex(chain))!=32:
        raise ValueError('Missing history digest')
    obj=dict(version=1,program=f.definitions.program,definitions=f.definitions.identity,
             chain=chain,state={k:getattr(f,k) for k in KEYS})
    raw=json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
    return json.loads(raw),hashlib.sha256(raw).hexdigest()


def restore(definitions,obj,digest,chain):
    state=obj['state']
    if set(state)!=set(KEYS) or obj['chain']!=chain:
        raise ValueError('Wrong history or state fields')
    for name in ('sequence','cycle','completed','aborted','orphan_words','discarded_words'):
        if type(state[name]) is not int or state[name]<0:
            raise ValueError('Invalid counter')
    words=state['words']
    if (not isinstance(words,list) or any(type(w) is not int or not 0<=w<=32767 for w in words)
            or state['word_order'] not in (0,64) or state['expected'] not in (200,260)
            or len(words)>=state['expected'] or len(words)>state['sequence']
            or state['zero']!=(-1 if state['expected']==260 else 100)):
        raise ValueError('Invalid pending list')
    start=state['start_cycle']
    if words:
        if (type(start) is not int or not 0<=start<=state['cycle']
                or (words[0] in (0o1776,0o1777))!=(state['expected']==260)
                or len(words)>1 and words[1] not in (0o77340,0o437)):
            raise ValueError('Invalid pending list origin')
    elif start is not None:
        raise ValueError('Unexpected start time')
    f=Framer(definitions)
    for k in KEYS:
        setattr(f,k,state[k] if k!='words' else words.copy())
    if save(f,chain)!=(obj,digest):
        raise ValueError('Checkpoint identity mismatch')
    return f
