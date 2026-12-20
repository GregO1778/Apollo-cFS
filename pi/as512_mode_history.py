"""Recover interrupted AS512 sender modes without changing receiver history."""
from lvdc_hardware_history import interpret


def reconstruct(frames, events):
    expected = {e['frame']['sequence']: e for e in events}
    if len(expected) != len(events):
        raise ValueError('Duplicate instruction evidence')
    pending, recovered = [], []
    last = cycle = pairs = 0
    receiver = None
    for f in frames:
        seq, tick, port, word = (f[k] for k in ('sequence','cycle','address','value'))
        if (any(type(n) is not int for n in (seq,tick,port,word))
                or seq != last+1 or tick < cycle or not 0 <= port < 1024 or not 0 <= word < 2**26):
            raise ValueError('Broken LVDC frame sequence')
        last, cycle = seq, tick
        if port & 0o177 == 6:
            receiver = (word >> 20) & 7
            last_mode = seq
            pending.append((seq, receiver))
            continue
        if interpret(port, word) is not None:
            continue
        if not pending:
            raise ValueError('Missing mode announcement')
        start, mode = pending.pop()
        pairs += 1
        if start == last_mode:
            continue
        e = expected.pop(seq, None)
        if (not e or e['frame'] != f or e['sender_mode'] != mode or
                e['receiver_mode'] != receiver or e['mode_matches'] != (mode == receiver)):
            raise ValueError('Mode reconstruction disagrees with sender evidence')
        recovered.append(dict(sequence=seq, announcement=start, receiver=receiver, sender=mode))
    if pending or expected or not pairs:
        raise ValueError('Incomplete mode history')
    return dict(frames=last, pairs=pairs, interrupted=recovered,
                disagreements=sum(x['receiver']!=x['sender'] for x in recovered))
