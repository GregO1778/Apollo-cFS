"""Verify a new branch from the last paused boundary of a closed wire capture."""
from boundary_recording import checksum
from mission_wire_history import Ledger, CLOCKS


def checked(row):
    body=dict(row)
    digest=body.pop('sha256')
    if checksum(body)!=digest:
        raise ValueError('Invalid boundary digest')
    return digest


def extend(header,previous,expected_hash,rows,on_barrier):
    if checked(previous)!=expected_hash or previous['kind']!='end':
        raise ValueError('Unknown parent recording')
    ledger=Ledger(header)
    old=previous['state']
    ledger.sequence=old['sequence']
    ledger.cycles=dict(old['cycles'])
    ledger.last_cycle=dict(ledger.cycles)
    ledger.counts={k:old['output_writes'][k]-header['initial_writes'][k] for k in CLOCKS}
    if min(ledger.counts.values())<0 or previous['index']!=ledger.sequence+1:
        raise ValueError('Invalid historical counters')
    ledger.finish(old)
    chain=previous['previous_sha256']
    ended=False
    for row in rows:
        if ended or row['index']!=ledger.sequence+1 or row['previous_sha256']!=chain:
            raise ValueError('Recording discontinuity')
        chain=checked(row)
        if row['kind']=='barrier':
            ledger.barrier(row['state'])
            on_barrier(row['state'])
        elif row['kind']=='end':
            ledger.finish(row['state'])
            ended=True
        else:
            raise ValueError('Unexpected continuation record')
    if not ended or ledger.sequence<=old['sequence']:
        raise ValueError('Incomplete continuation')
    return dict(history=ledger.status(),chain=chain,added_barriers=ledger.sequence-old['sequence'],
                added_frames={k:ledger.counts[k]+header['initial_writes'][k]-old['output_writes'][k] for k in CLOCKS})
