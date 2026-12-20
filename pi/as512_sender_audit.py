"""Resolve interrupted LVDC transmissions without rewriting receiver modes."""
import hashlib,json
from collections import Counter
from lvdc_downlink_history import Decoder
from as512_interrupted_transmissions import identify,listing,transmission_sites

def reconcile_stream(lines, windows, expected_barriers, expected_writes):
    decoder=Decoder()
    source=listing()
    sites=transmission_sites(source)
    events=[]
    kinds=Counter()
    digest=hashlib.sha256()
    scale=23
    step=0
    for row in lines:
        n,frames=json.loads(row)
        if type(n)!=int or n!=step+1 or not isinstance(frames,list):
            raise ValueError('Boundary missing or reordered')
        step=n
        digest.update(row)
        for frame in frames:
            result=decoder.consume(frame)
            kind=result['kind']
            if kind=='position_rescale':scale=result['scale_exponent']
            if kind=='interrupted_output':
                evidence=windows.get(frame['cycle'])
                if not evidence:raise ValueError('Missing instruction evidence')
                item=identify(frame,decoder.mode,scale,evidence,source,sites)
                events.append(dict(item,step=step,seconds=frame['cycle']*168/2048000))
            if kind=='unclassified_output':raise ValueError('Unknown telemetry word')
            kinds[kind]+=1
    if step!=expected_barriers or decoder.sequence!=expected_writes:
        raise ValueError('Incomplete full history')
    if {x['frame']['cycle'] for x in events}!=set(windows):
        raise ValueError('Unexpected instruction windows')
    return dict(steps=step,frames=decoder.sequence,sha256=digest.hexdigest(),
                kinds=dict(kinds),events=events,marker=decoder.marker,
                receiver_disagreements=sum(not x['mode_matches'] for x in events),
                unresolved_scales=sum(x['scale'] is None for x in events),
                four_computer_capture=False)
