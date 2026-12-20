import copy
import unittest
from mission_wire_history import CLOCKS, PROGRAMS, Ledger
from wire_loss_qualification import challenge


class LossTests(unittest.TestCase):
    def setUp(self):
        sources = {n: dict(program=PROGRAMS[n], clock_seconds=list(c), image_sha256='1'*64,
                           engine_sha256='2'*64, definitions_sha256='3'*64)
                   for n, c in CLOCKS.items()}
        self.ledger = Ledger(dict(session_id='case', sequence=0, format='apollo-wire-history-v1',
                                  sources=sources, initial_cycles=dict.fromkeys(CLOCKS, 0),
                                  initial_writes=dict.fromkeys(CLOCKS, 11)))
        self.row = dict(session_id='case', sequence=1, all_computers_paused=True,
                        cycles=dict.fromkeys(CLOCKS, 4), capture_drained=dict.fromkeys(CLOCKS, True),
                        frames={n: [dict(sequence=i, cycle=i, address=9, value=6)
                                    for i in (1, 2)] for n in CLOCKS})

    def test_every_cpu_and_tail(self):
        before = copy.deepcopy(self.row)
        for n in CLOCKS:
            result = challenge(self.ledger, self.row, n)
            self.assertEqual(len(result['rejected']), 6)
            self.assertEqual(result['rejected']['tail_loss']['stage'], 'counter')
        self.assertEqual(before, self.row)
        self.assertEqual(self.ledger.sequence, 0)
        self.ledger.barrier(self.row)

    def test_empty_exposure_cannot_pass(self):
        self.row['frames']['LM'].pop()
        with self.assertRaises(ValueError):
            challenge(self.ledger, self.row, 'LM')
