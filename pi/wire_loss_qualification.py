"""Reproduce output losses on copies of real barriers and test rejection.

This compares the recorded boundaries to engine write counters. It cannot
detect a producer that changes both a stream and its independent counters.
"""
import copy
import hashlib
import json
from pathlib import Path

from mission_wire_history import CLOCKS, Ledger, verify
from segmented_recording import iter_lines


def challenge(ledger, row, computer):
    """Run negative cases without ever changing the accepted history."""
    frames = row['frames'][computer]
    if len(frames) < 2:
        raise ValueError('Need two recorded outputs from the same barrier')
    cases = {}
    for name in ('gap', 'duplicate', 'reversed', 'late', 'undrained', 'tail_loss'):
        candidate = copy.deepcopy(ledger)
        changed = copy.deepcopy(row)
        batch = changed['frames'][computer]
        if name == 'gap':
            del batch[0]
        elif name == 'duplicate':
            batch.insert(1, batch[0].copy())
        elif name == 'reversed':
            batch[:2] = batch[1::-1]
        elif name == 'late':
            batch[-1]['cycle'] = row['cycles'][computer] + 1
        elif name == 'undrained':
            changed['capture_drained'][computer] = False
        else:
            batch.pop()
        stage = 'barrier'
        try:
            candidate.barrier(changed)
            if name == 'tail_loss':
                # Use the unmodified prefix to reconstruct the expected total.
                reference = copy.deepcopy(ledger)
                reference.barrier(row)
                writes = {n: reference.counts[n] + ledger.header['initial_writes'][n]
                          for n in CLOCKS}
                stage = 'counter'
                candidate.finish(dict(session_id=row['session_id'], sequence=row['sequence'],
                                      cycles=row['cycles'], output_writes=writes))
        except ValueError as exc:
            if stage == 'barrier' and candidate.status() != ledger.status():
                raise ValueError('Rejected batch advanced counters') from exc
            if (stage == 'counter') != (name == 'tail_loss'):
                raise
            cases[name] = dict(stage=stage, reason=str(exc))
        else:
            raise ValueError('Undetected output fault ' + name)
    return dict(barrier=row['sequence'], first_sequence=frames[0]['sequence'],
                last_sequence=frames[-1]['sequence'], rejected=cases)


def qualify(path):
    path = Path(path)
    initial_hash = hashlib.sha256(path.read_bytes()).hexdigest()
    integrity = verify(path)
    probes = {}
    ledger = None
    for line in iter_lines(path):
        event = json.loads(line)
        row = event['state']
        if event['kind'] == 'start':
            ledger = Ledger(row)
        elif event['kind'] == 'barrier':
            for n in CLOCKS:
                if n not in probes and len(row['frames'][n]) >= 2:
                    probes[n] = challenge(ledger, row, n)
            ledger.barrier(row)
        elif event['kind'] == 'end':
            ledger.finish(row)
    if probes.keys() != CLOCKS.keys():
        raise ValueError('Insufficient original output coverage')
    if any(integrity[k] != v for k, v in ledger.status().items()):
        raise ValueError('Replay differs from original totals')
    if initial_hash != hashlib.sha256(path.read_bytes()).hexdigest():
        raise ValueError('Changed recording')
    return dict(manifest_sha256=initial_hash, integrity=integrity, probes=probes,
                rejected=sum(len(p['rejected']) for p in probes.values()),
                coverage='First multi-output barrier per processor. Tail loss uses a synthetic prefix counter. Full recording checked against the actual final counters.')
