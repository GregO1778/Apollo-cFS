"""One-way raw wire transport with bounded sender memory.

The sender never claims durable storage. Only a verified receiver manifest
counts as evidence. A stalled pipe applies backpressure at the next write.
"""
import json
from boundary_recording import checksum
from mission_wire_history import Ledger, MissionWireHistory, verify


class Sender(MissionWireHistory):
    def __init__(self, stream, header, max_bytes, *, segment_bytes):
        if type(segment_bytes) is not int or not 1024 <= segment_bytes <= max_bytes:
            raise ValueError('Explicit relay limits required')
        self.stream = stream
        self.record = self
        self.ledger = Ledger(header)
        self.active = True
        self.error = None
        self.last = '0' * 64
        self.rows = self.size = 0
        self.limit = max_bytes
        self.row_limit = segment_bytes
        self._send('start', header)

    def _send(self, kind, state):
        if not self.active:
            raise ValueError('Relay is closed')
        row = dict(index=self.rows, kind=kind, previous_sha256=self.last, state=state)
        row['sha256'] = checksum(row)
        data = (json.dumps(row, allow_nan=False) + '\n').encode()
        if len(data) > self.row_limit or self.size + len(data) > self.limit:
            raise OSError('Relay byte budget exhausted')
        if self.stream.write(data) != len(data):
            raise OSError('Incomplete relay write')
        self.stream.flush()
        self.size += len(data)
        self.last = row['sha256']
        self.rows += 1

    def append(self, sequence, cycles, frames, capture_drained):
        row = dict(session_id=self.ledger.header['session_id'], sequence=sequence,
                   all_computers_paused=True, cycles=cycles, frames=frames,
                   capture_drained=capture_drained)
        self.ledger.barrier(row)
        self._send('barrier', row)

    def finish(self, output_writes):
        row = dict(session_id=self.ledger.header['session_id'], sequence=self.ledger.sequence,
                   cycles=self.ledger.cycles, output_writes=output_writes)
        self.ledger.finish(row)
        self._send('end', row)
        self.active = False

    def status(self):
        return dict(**self.ledger.status(), complete=False, active=self.active,
                    sent_bytes=self.size, receiver_verification_required=True)


def receive(stream, directory, max_bytes, segment_bytes, confirm, *, prefix_guard=None):
    """Check the sender chain, then re-record locally with fsync and verify."""
    if prefix_guard is not None and (prefix_guard.position or prefix_guard.matched or prefix_guard.failed):
        raise ValueError('Fresh prefix guard required for each receiver')
    record = None
    try:
        while True:
            data = stream.readline(segment_bytes + 1)
            if len(data) > segment_bytes or not data.endswith(b'\n'):
                raise ValueError('Truncated or oversized relay record')
            row = json.loads(data)
            digest = row.pop('sha256')
            if digest != checksum(row) or set(row) != {'state','previous_sha256','index','kind'}:
                raise ValueError('Bad relay checksum or row fields')
            index = 0 if record is None else record.record.rows
            prev = '0'*64 if record is None else record.record.last
            if type(row['index']) is not int or row['index'] != index or row['previous_sha256'] != prev:
                raise ValueError('Broken relay chain')
            if prefix_guard is not None:prefix_guard.observe(row)
            state = row['state']
            if record is None and row['kind'] == 'start':
                record = MissionWireHistory(directory, state, max_bytes, segment_bytes=segment_bytes)
            elif record is not None and row['kind'] == 'barrier':
                # Validate the sender session and paused flag before re-encoding.
                if state.get('session_id') != record.ledger.header['session_id'] or state.get('all_computers_paused') is not True:
                    raise ValueError('Wrong session or unpaused relay')
                record.append(state['sequence'], state['cycles'], state['frames'], state['capture_drained'])
            elif record is not None and row['kind'] == 'end':
                record.ledger.finish(state)
                if stream.read(1) or confirm() is not True:
                    raise ValueError('Trailing data or unsuccessful transport')
                record.finish(state['output_writes'])
                if record.record.last != digest:
                    raise ValueError('Receiver chain mismatch')
                return record.path, verify(record.path)
            else:
                raise ValueError('Invalid relay record order')
            if record.record.last != digest:
                raise ValueError('Receiver chain mismatch')
    except BaseException as exc:
        if record is not None and record.record.active:
            record.record._fail(exc)
        raise
