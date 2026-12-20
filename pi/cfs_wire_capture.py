"""Strict bounded decoding of paused original-AGC electrical output groups."""
def drain(bridge,target):
    if target not in ('CM','LM'):raise ValueError('Original AGC output capture required')
    frames=[]
    for _ in range(1024):
        packet=bridge.command(target,'wire_batch');state=packet['state'];rows=state.get('wire_batch');empty=state.get('wire_batch_empty')
        if not isinstance(rows,list) or len(rows)>8 or type(empty) is not bool or (not empty and len(rows)!=8):
            raise ValueError('Complete bounded electrical output batch required')
        for row in rows:
            if not isinstance(row,list) or len(row)!=4 or any(type(v) is not int for v in row):raise ValueError('Four integer output fields required')
            address,value,cycle,sequence=row
            if not 0<=address<=0o777 or not 0<=value<=0o77777 or not 0<=cycle<=packet['cycles'] or sequence<1:raise ValueError('Invalid or future electrical output')
            if frames and (sequence!=frames[-1]['sequence']+1 or cycle<frames[-1]['cycle']):raise ValueError('Missing, duplicated or reversed electrical output')
            frames.append(dict(address=address,value=value,cycle=cycle,sequence=sequence))
        if empty:return frames
    raise ValueError('Electrical output drain exceeded bounded capture capacity')
