import io
import json
from pathlib import Path
import tempfile
import unittest

from mission_wire_relay import Sender, receive
from mission_wire_history import CLOCKS, PROGRAMS
from segmented_recording import iter_lines


class RelayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        program = {n: dict(program=PROGRAMS[n], clock_seconds=list(c), image_sha256='1'*64,
                           engine_sha256='2'*64, definitions_sha256='3'*64)
                   for n, c in CLOCKS.items()}
        header = dict(session_id='case', sequence=0, format='apollo-wire-history-v1',
                      sources=program, initial_cycles=dict.fromkeys(CLOCKS, 0),
                      initial_writes=dict.fromkeys(CLOCKS, 4))
        output = io.BytesIO()
        relay = Sender(output, header, 65536, segment_bytes=2048)
        for i in range(1, 7):
            frames = {n: [dict(sequence=i, cycle=i, address=9, value=6)] for n in CLOCKS}
            relay.append(i, dict.fromkeys(CLOCKS, i), frames, dict.fromkeys(CLOCKS, True))
        relay.finish(dict.fromkeys(CLOCKS, 10))
        self.assertFalse(relay.status()['complete'])
        self.data = output.getvalue()

    def receive(self, data, success=True):
        return receive(io.BytesIO(data), self.directory, 65536, 2048, lambda: success)

    def test_replay_every_row_across_segments(self):
        path, report = self.receive(self.data)
        self.assertTrue(report['output_counts_reconciled'])
        self.assertEqual(report['barriers'], 6)
        self.assertEqual(''.join(iter_lines(path)).encode(), self.data)
        self.assertGreater(len(json.loads(path.read_bytes())['parts']), 1)

    def test_bad_streams_never_publish(self):
        lines = self.data.splitlines(keepends=True)
        for data in (self.data[:-1], self.data + b'X',
                     self.data.replace(b'"value": 6', b'"value": 9', 1),
                     b''.join(lines[:3]+lines[4:]), b''.join(lines[:3]+lines[2:])):
            with self.assertRaises(ValueError):
                self.receive(data)
        self.assertFalse(list(self.directory.glob('*.segments.json')))

    def test_transport_failure_even_after_valid_trailer(self):
        with self.assertRaises(ValueError):
            self.receive(self.data, False)
        self.assertFalse(list(self.directory.glob('*.segments.json')))
